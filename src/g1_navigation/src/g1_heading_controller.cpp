#ifdef G1_MPPI_ALIGNMENT
#define XTENSOR_USE_XSIMD
#include <xsimd/xsimd.hpp>
#define XTENSOR_DEFAULT_ALLOCATOR(T) xsimd::aligned_allocator<T, G1_MPPI_ALIGNMENT>
#endif
#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string_view>

#include <angles/angles.h>
#include <nav2_core/controller.hpp>
#include <nav2_core/exceptions.hpp>
#include <nav2_mppi_controller/controller.hpp>
#include <nav2_costmap_2d/costmap_filters/filter_values.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_util/robot_utils.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "precision_control.hpp"
#include "navigation_recovery_geometry.hpp"

namespace g1_navigation {

// MPPI owns path tracking. Tight goals turn while there is room, retaining XY
// feedback; aligned final closing uses the same checked coupled pose command.
class G1HeadingController final : public nav2_core::Controller {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                 std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    const auto node=parent.lock();
    if(!node)throw std::runtime_error("G1 controller node expired");
    logger_=node->get_logger();clock_=node->get_clock();tf_=tf;costmap_=costmap;
    nav2_util::declare_parameter_if_not_declared(node,"escape_body_footprint",rclcpp::ParameterValue(std::string{}));
    const auto footprint=node->get_parameter("escape_body_footprint").as_string();
    std::vector<geometry_msgs::msg::Point> points;
    if(footprint.empty())points=costmap->getRobotFootprint();
    else if(!nav2_costmap_2d::makeFootprintFromString(footprint,points))
      throw std::runtime_error("Invalid shared body footprint");
    body_.clear();
    for(const auto& p:points)body_.emplace_back(p.x,p.y);
    const auto read=[&](const std::string& key,double fallback) {
      nav2_util::declare_parameter_if_not_declared(node,name+"."+key,rclcpp::ParameterValue(fallback));
      return node->get_parameter(name+"."+key).as_double();
    };
    max_x_=read("vx_max",.5);reset_period_=read("reset_period",1.);
    approach_distance_=read("precision_approach_distance",.6);
    goal_distance_=read("goal_heading_distance",.8);
    max_y_=read("vy_max",.25);max_yaw_=read("wz_max",.5);
    ax_=read("heading_linear_acceleration",.5);ay_=read("heading_lateral_acceleration",.4);
    aw_=read("heading_angular_acceleration",.5);
    response_time_=read("heading_response_time",.35);
    min_translation_=read("heading_min_translation",.10);
    min_lateral_=read("heading_min_lateral_translation",min_translation_);
    dt_=1./node->get_parameter("controller_frequency").as_double();
    for(double value:{max_x_,max_y_,max_yaw_,ax_,ay_,aw_,dt_,reset_period_,approach_distance_,goal_distance_})
      if(!std::isfinite(value)||value<=0)throw std::runtime_error("Invalid G1 controller parameter");
    if(!std::isfinite(response_time_)||response_time_<=0)
      throw std::runtime_error("Invalid G1 approach response parameter");
    for(double speed:{min_translation_,min_lateral_})
      if(!std::isfinite(speed)||speed<0||speed>recovery::escapeMaxSpeed)
        throw std::runtime_error("Invalid G1 approach step speed");
    nav2_util::declare_parameter_if_not_declared(node,name+".primary_controller",
        rclcpp::ParameterValue(std::string("nav2_mppi_controller::MPPIController")));
    const auto type=node->get_parameter(name+".primary_controller").as_string();
    if(type!="nav2_mppi_controller::MPPIController"&&
       type!="nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")
      throw std::runtime_error("Unsupported G1 local controller");
    is_mppi_=type=="nav2_mppi_controller::MPPIController";
    // MPPI is linked for its public reset() API. Construct that native type
    // directly; nested pluginlib loading would register its factory against
    // this wrapper library instead of the MPPI library.
    if(is_mppi_)primary_=std::make_shared<nav2_mppi_controller::MPPIController>();
    else primary_=loader_.createUniqueInstance(type);
    primary_->configure(parent,name,tf,costmap);
    RCLCPP_INFO(logger_,"Native path and turn control; checked coupled XY/yaw correction near the goal");
  }
  void activate() override {resetTask();last_time_=-std::numeric_limits<double>::infinity();primary_->activate();}
  void deactivate() override {primary_->deactivate();}
  void cleanup() override {primary_->cleanup();primary_.reset();path_.poses.clear();resetTask();}
  void setSpeedLimit(const double& limit,const bool& percentage) override {
    std::lock_guard<std::mutex> lock(mutex_);
    speed_scale_=limit==nav2_costmap_2d::NO_SPEED_LIMIT?1.:
        std::clamp(percentage?limit/100.:limit/max_x_,0.,1.);
    primary_->setSpeedLimit(limit,percentage);
  }
  void setPlan(const nav_msgs::msg::Path& path) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!path_.poses.empty()&&!path.poses.empty()) {
      const auto& a=path_.poses.back().pose;const auto& b=path.poses.back().pose;
      if(!sameGoalReference({path_.header.frame_id,a.position.x,a.position.y,tf2::getYaw(a.orientation)},
                            {path.header.frame_id,b.position.x,b.position.y,tf2::getYaw(b.orientation)}))resetTask();
    }
    path_=path;primary_->setPlan(path);
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* checker) override {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now=clock_->now().seconds();
    const double elapsed=now-last_time_;
    if(now<last_time_||now-last_time_>reset_period_) {resetTask();last_command_=velocity;}
    last_time_=now;
    if(!std::isfinite(task_started_))task_started_=now;
    auto* arrival=dynamic_cast<GoalReferenceConsumer*>(checker);
    double distance=std::numeric_limits<double>::infinity(),yaw=distance,angle=0.,dx=0.,dy=0.;
    if(!path_.poses.empty()) {
      const auto& goal=path_.poses.back().pose;
      if(arrival) {
        arrival->setGoalReference({path_.header.frame_id,goal.position.x,goal.position.y,tf2::getYaw(goal.orientation)});
        arrival->setGoalError(std::numeric_limits<double>::quiet_NaN(),0.);
      }
      auto robot=pose;
      if(robot.header.frame_id!=path_.header.frame_id && !nav2_util::transformPoseInTargetFrame(
          pose,robot,*tf_,path_.header.frame_id))throw nav2_core::PlannerException("Cannot transform current goal frame");
      distance=std::hypot(goal.position.x-robot.pose.position.x,goal.position.y-robot.pose.position.y);
      const double heading=tf2::getYaw(robot.pose.orientation);
      const double ex=goal.position.x-robot.pose.position.x,ey=goal.position.y-robot.pose.position.y;
      if(!have_mean_error_) {mean_error_={ex,ey};have_mean_error_=true;}
      else {
        const double blend=-std::expm1(-elapsed/.2);
        mean_error_[0]+=blend*(ex-mean_error_[0]);
        mean_error_[1]+=blend*(ey-mean_error_[1]);
      }
      dx=std::cos(heading)*ex+std::sin(heading)*ey;dy=-std::sin(heading)*ex+std::cos(heading)*ey;
      angle=angles::shortest_angular_distance(heading,tf2::getYaw(goal.orientation));
      yaw=std::abs(angle);if(arrival)arrival->setGoalError(distance,angle);
    }
    const bool mppi_tracking=is_mppi_&&!path_.poses.empty();
    const bool near_goal=distance<=approach_distance_+.20;
    const bool hardware_gait=min_translation_>0.||min_lateral_>0.;
    const bool real_transit=!near_goal&&hardware_gait;
    const bool was_closing=last_checked_closing_;
    constexpr double aligned_range=.40, turning_range=.20;
    const std::array<double,3> position{pose.pose.position.x,pose.pose.position.y,tf2::getYaw(pose.pose.orientation)};
    const std::array<double,3> requested{last_command_.linear.x,last_command_.linear.y,last_command_.angular.z};
    const std::array<double,3> measured{velocity.linear.x,velocity.linear.y,velocity.angular.z};
    const bool stalled=ineffective_.update(now,
        position,requested,measured,
        mppi_tracking&&last_mppi_command_&&speed_scale_>0.,near_goal,
        real_transit?minimumStepSpeed(requested[0],requested[1]):.06,real_transit?1.:2.);
    if(closing_response_.update(now,position,requested,measured,
          was_closing&&hardware_gait&&distance<=aligned_range&&speed_scale_>0.&&
          std::hypot(requested[0],requested[1])>.03,true,.06,.8)) {
      closing_step_until_=now+1.;
      RCLCPP_INFO(logger_,"Checked final approach had no measured progress; increasing step speed");
    }
    last_mppi_command_=last_checked_closing_=false;
    closing_after_stall_=near_goal&&(closing_after_stall_||stalled);
    const auto zero=[&]() {
      closing_after_stall_=false;turn_while_walking_=false;
      closing_step_until_=0.;
      geometry_msgs::msg::TwistStamped command;command.header=pose.header;last_command_=command.twist;
      return command;
    };
    if(speed_scale_<=0.)return zero();
    if(mppi_tracking) {
      geometry_msgs::msg::Pose tolerance;geometry_msgs::msg::Twist stopped;
      if(checker&&checker->getTolerances(tolerance,stopped)) {
        // Keep the requested endpoint as the arrival reference. Only the
        // closing command aims at a nearby stand when its centre cannot fit.
        const double yaw_tolerance=std::abs(tf2::getYaw(tolerance.orientation));
        // Look one body diameter beyond the existing closing region. Entry
        // still requires a free turn and the complete final-heading segment.
        const double entry_distance=goal_distance_+2*costmap_->getLayeredCostmap()->getCircumscribedRadius();
        if(distance<=entry_distance)stand_=goalStand(path_.poses.back(),tolerance.position.x,yaw_tolerance,angle);
        const double stand_offset=stand_?std::hypot(
            stand_->pose.position.x-path_.poses.back().pose.position.x,
            stand_->pose.position.y-path_.poses.back().pose.position.y):0.;
        // The original goal remains the arrival reference. The commanded
        // stand may use half the existing yaw tolerance to leave more XY
        // room beside a bench, rather than insisting on one boundary pose.
        const double stand_angle=stand_?angles::shortest_angular_distance(
            tf2::getYaw(path_.poses.back().pose.orientation),tf2::getYaw(stand_->pose.orientation)):0.;
        const double closing_angle=angles::normalize_angle(angle+stand_angle);
        const double closing_yaw=std::abs(closing_angle);
        const double align_yaw_tolerance=.5*std::max(0.,yaw_tolerance-std::abs(stand_angle));
        // Arrival uses the configured circle. A moving approach leaves
        // settling room where the selected stand has space for it.
        const double position_limit=tolerance.position.x;
        const double landing_radius=stand_?std::min(position_limit,.7*position_limit+stand_offset):position_limit;
        if(arrival)arrival->setGoalError(distance,angle,position_limit);
        // Finish a requested stop before sending another walking step. A
        // transient excursion during the last step is not a stopped pose.
        // The goal checker still rejects out-of-range or moving observations.
        if(stopping_) {
          if(std::hypot(velocity.linear.x,velocity.linear.y)>stopped.linear.x ||
             std::abs(velocity.angular.z)>stopped.angular.z)return zero();
          // Let a body sway return before starting another step. Arrival
          // still uses the current, unfiltered pose and measured velocity.
          if((distance<=position_limit||std::hypot(mean_error_[0],mean_error_[1])<=position_limit)&&
              yaw<=yaw_tolerance)return zero();
          stopping_=false;
        }
        if(prealigning_&&closing_yaw<=align_yaw_tolerance) {prealigning_=false;prealigned_=true;}
        constexpr double max_turn_approach=1.10;
        const double turning_lead=std::clamp(recovery::escapeMaxSpeed*closing_yaw/(.8*max_yaw_),
            aligned_range,max_turn_approach);
        const bool turn_in_range=closing_yaw>2*yaw_tolerance&&distance<=turning_lead;
        bool stand_can_turn=closing_yaw<=2*yaw_tolerance;
        if(!prealigned_&&!prealigning_&&distance<=entry_distance&&distance>tolerance.position.x&&
            closing_yaw>2*yaw_tolerance) {
          prealign_pose_=pose;
          // Hold the predicted stopping position rather than pulling back to
          // the position at which a moving robot first entered this region.
          const double heading=tf2::getYaw(pose.pose.orientation);
          const auto stopping=[&](double v,double a){return v*dt_+v*std::abs(v)/(2*a);};
          const double sx=stopping(velocity.linear.x,ax_),sy=stopping(velocity.linear.y,ay_);
          prealign_pose_.pose.position.x+=std::cos(heading)*sx-std::sin(heading)*sy;
          prealign_pose_.pose.position.y+=std::sin(heading)*sx+std::cos(heading)*sy;
          const bool early_turn=distance>turning_range&&(distance<=aligned_range||turn_in_range);
          prealigning_=needsPrealignment(prealign_pose_,pose,stand_?*stand_:path_.poses.back(),
              early_turn,stand_can_turn);
          if(prealigning_)RCLCPP_INFO_THROTTLE(logger_,*clock_,2000,
              "Prealigning at checked braking pose: goal distance %.1f cm, heading error %.1f deg",
              100*distance,180/M_PI*closing_yaw);
        }
        if(prealigning_) {
          geometry_msgs::msg::TwistStamped correction;correction.header=pose.header;
          const double heading=tf2::getYaw(pose.pose.orientation);
          const double ex=prealign_pose_.pose.position.x-pose.pose.position.x;
          const double ey=prealign_pose_.pose.position.y-pose.pose.position.y;
          correction.twist.linear.x=std::clamp(1.5*(std::cos(heading)*ex+std::sin(heading)*ey),-.12,.12);
          correction.twist.linear.y=std::clamp(1.5*(-std::sin(heading)*ex+std::cos(heading)*ey),-.12,.12);
          correction.twist.angular.z=closingTurn(closing_angle,velocity.angular.z);
          boundCorrection(correction.twist);
          if(prepareCorrection(pose,velocity,correction.twist)) {last_command_=correction.twist;return correction;}
          prealigning_=false;
        }
        const bool inside=distance<=position_limit&&yaw<=std::abs(tf2::getYaw(tolerance.orientation));
        // The checker owns the single stopped interval; braking does not
        // count as arrival. Reassess the closing target after motion ends.
        const bool stationary=std::hypot(velocity.linear.x,velocity.linear.y)<=stopped.linear.x&&
            std::hypot(last_command_.linear.x,last_command_.linear.y)<=stopped.linear.x;
        // A moving approach leaves room for the body to settle. An already
        // stationary pose uses the complete configured arrival circle.
        if(inside) {
          const double speed=std::hypot(last_command_.linear.x,last_command_.linear.y);
          const double braking_time=response_time_+speed/(2*std::min(ax_,ay_));
          const bool can_finish_step=was_closing&&std::hypot(mean_error_[0],mean_error_[1])<=position_limit&&
              std::hypot(dx-braking_time*last_command_.linear.x,dy-braking_time*last_command_.linear.y)<=position_limit&&
              std::abs(angle-.5*velocity.angular.z)<=yaw_tolerance;
          if(stationary||distance<=landing_radius||can_finish_step){stopping_=true;return zero();}
        }
        // A few cm/s of MPPI sample averaging may never activate a walking
        // step. Keep the existing checked closing after an early turn so
        // ordinary path tracking cannot undo alignment near the goal. A
        // larger turn keeps the shorter entry range.
        const double closing_range=yaw<=2*yaw_tolerance?aligned_range:turning_range;
        // Room to turn at the stand leaves a checked option if walking and
        // yaw do not progress together exactly as predicted.
        const bool walk_and_turn=stand_can_turn&&distance<=max_turn_approach&&
            (turn_while_walking_||turn_in_range);
        if(prealigned_||distance<=closing_range||closing_after_stall_||walk_and_turn) {
          if(stand_) {
            auto robot=pose;
            if(robot.header.frame_id!=stand_->header.frame_id && !nav2_util::transformPoseInTargetFrame(
                pose,robot,*tf_,stand_->header.frame_id))throw nav2_core::PlannerException("Cannot transform closing stand");
            const double h=tf2::getYaw(robot.pose.orientation);
            const double ex=stand_->pose.position.x-robot.pose.position.x,ey=stand_->pose.position.y-robot.pose.position.y;
            dx=std::cos(h)*ex+std::sin(h)*ey;dy=-std::sin(h)*ex+std::cos(h)*ey;
          }
          const double closing_distance=std::max(1e-8,std::hypot(dx,dy));
          const double acceleration=std::min(ax_,ay_);
          // Brake against the point we actually steer toward. A shifted
          // stand can be 5 cm from the requested centre: using the centre's
          // error here kept asking for a full step millimetres from the stand.
          const double stopping_radius=.5*std::max(0.,position_limit-stand_offset);
          const double remaining=std::max(0.,closing_distance-stopping_radius);
          // Solve v*response + v²/(2*a) = remaining for a continuous speed
          // envelope. Instantaneous gait velocity no longer latches a stop
          // outside the arrival circle. Small corrections retain step authority;
          // a constrained stand still uses its own remaining distance.
          const double response=response_time_;
          const auto speedForRunout=[&](double runout) {
            const double delayed_speed=acceleration*response;
            return std::sqrt(delayed_speed*delayed_speed+2*acceleration*runout)-delayed_speed;
          };
          const double braking_speed=speedForRunout(remaining);
          // Use the slower landing envelope only near the stop. Earlier in
          // the approach the remaining distance can absorb faster steps.
          const double landing_range=2.5*position_limit;
          const double landing_runout=position_limit+landing_radius+
              std::max(0.,closing_distance-landing_range);
          const double step_speed=minimumStepSpeed(dx,dy);
          const double approach_speed=std::min(recovery::escapeMaxSpeed,
              std::max(step_speed,speedForRunout(landing_runout)));
          double speed=remaining>0.?std::min({approach_speed,max_x_*speed_scale_,
              std::max(step_speed,2.*closing_distance),std::max({step_speed,.08,braking_speed})}):0.;
          if(closing_distance>turning_range&&closing_yaw>yaw_tolerance) {
            // Give the remaining turn time to finish during the approach.
            // The inner position loop retains full drift correction authority.
            const double turn_rate=.8*max_yaw_*speed_scale_;
            const double turn_time=closing_yaw/turn_rate+turn_rate/aw_;
            speed=std::min(speed,closing_distance/turn_time);
          }
          const bool take_step=now<closing_step_until_&&distance>position_limit&&distance<=aligned_range&&
              closing_yaw<=yaw_tolerance&&remaining>0.;
          const auto make_command=[&](bool step) {
            const double v=step?std::max(speed,std::min(recovery::escapeMaxSpeed,max_x_*speed_scale_)):speed;
            geometry_msgs::msg::TwistStamped command;command.header=pose.header;
            command.twist.linear.x=v*dx/closing_distance;
            command.twist.linear.y=v*dy/closing_distance;
            const double yaw_deadband=distance<=3.*position_limit?
                std::clamp(2*align_yaw_tolerance-closing_yaw,0.,align_yaw_tolerance):0.;
            command.twist.angular.z=closingTurn(closing_angle,velocity.angular.z,yaw_deadband);
            boundCorrection(command.twist);
            return command;
          };
          const auto* target=stand_?&*stand_:&path_.poses.back();
          auto correction=make_command(take_step);
          bool admissible=prepareCorrection(pose,velocity,correction.twist,target);
          if(take_step&&!admissible) {
            closing_step_until_=0.;
            correction=make_command(false);
            admissible=prepareCorrection(pose,velocity,correction.twist,target);
          }
          if(admissible) {
            if(walk_and_turn&&!turn_while_walking_)RCLCPP_INFO_THROTTLE(logger_,*clock_,3000,
                "Turning during checked approach: goal distance %.1f cm, heading error %.1f deg",
                100*distance,180/M_PI*closing_yaw);
            turn_while_walking_=walk_and_turn;
            if(stalled)RCLCPP_INFO(logger_,
                "MPPI made no pose progress for 2 s; using checked pose correction at %.1f cm",100*distance);
            RCLCPP_INFO_THROTTLE(logger_,*clock_,3000,
                "Checked final position correction: error %.1f cm, yaw %.1f deg",100*distance,180/M_PI*angle);
            last_command_=correction.twist;last_checked_closing_=true;return correction;
          }
        }
      }
    }
    // A blocked direct connection goes back to native MPPI and all its
    // critics. Retain the checked approach only while it can keep executing.
    closing_after_stall_=false;turn_while_walking_=false;closing_step_until_=0.;
    if(mppi_tracking) {
      // After a turn the original gait can remain stationary at 5--8 cm/s.
      // Reuse the checked route departure for one step, then return to MPPI.
      if(real_transit&&(stalled||now<resume_until_)) {
        if(stalled)resume_until_=now+.8;
        if(auto departure=checkedDeparture(pose,velocity,true)) {
          if(stalled) {
            static_cast<nav2_mppi_controller::MPPIController&>(*primary_).reset();
            primary_->setPlan(path_);
            RCLCPP_INFO(logger_,"Resuming the walk along a checked route after ineffective low speed");
          }
          last_command_=departure->twist;
          return *departure;
        }
        resume_until_=0.;
      }
      if(stalled) {
        static_cast<nav2_mppi_controller::MPPIController&>(*primary_).reset();
        primary_->setPlan(path_);
        RCLCPP_WARN(logger_,"No pose progress at low speed; reseeding MPPI once");
      }
      const double approach=distance>=approach_distance_?1.:
          std::clamp(std::max(distance/approach_distance_,std::min(.6,yaw/.8)),.40,1.);
      primary_->setSpeedLimit(100.*std::min(speed_scale_,approach),true);
    }
    try {
      auto command=primary_->computeVelocityCommands(pose,velocity,checker);
      last_command_=command.twist;last_mppi_command_=mppi_tracking;return command;
    }
    catch(const nav2_core::PlannerException&) {throw;}
    catch(const std::runtime_error& e) {
      if(mppi_tracking&&now-task_started_<2.&&distance>approach_distance_&&
          std::string_view(e.what())=="Optimizer fail to compute path") {
        if(auto departure=checkedDeparture(pose,velocity)) {
          RCLCPP_INFO_THROTTLE(logger_,*clock_,2000,"MPPI startup retry: following a checked short departure");
          last_command_=departure->twist;
          return *departure;
        }
      }
      throw nav2_core::PlannerException(std::string("MPPI: ")+e.what());
    }
  }
 private:
  double minimumStepSpeed(double x,double y) const {
    const double length=std::hypot(x,y);
    const double lateral_share=length>0.?std::abs(y)/length:0.;
    return min_translation_+(min_lateral_-min_translation_)*lateral_share;
  }
  double closingTurn(double angle,double measured_rate,double deadband=0.) const {
    // Account for the gait response before applying the angular stopping
    // envelope. The downstream smoother also ramps a zero-speed request.
    const double toward=std::max(0.,std::copysign(1.,angle)*measured_rate);
    const double remaining=std::max(0.,std::abs(angle)-.5*toward-deadband);
    return std::copysign(std::min({max_yaw_*speed_scale_,3.*remaining,
        std::sqrt(2*aw_*remaining)}),angle);
  }
  std::optional<geometry_msgs::msg::TwistStamped> checkedDeparture(
      const geometry_msgs::msg::PoseStamped& pose,const geometry_msgs::msg::Twist& velocity,
      bool resume_walk=false) {
    auto current=pose;
    if(current.header.frame_id!=path_.header.frame_id&&!nav2_util::transformPoseInTargetFrame(
        pose,current,*tf_,path_.header.frame_id))return {};
    const auto distance=[&](const auto& waypoint){return std::hypot(
        waypoint.pose.position.x-current.pose.position.x,waypoint.pose.position.y-current.pose.position.y);};
    const auto closest=std::min_element(path_.poses.begin(),path_.poses.end(),
        [&](const auto& a,const auto& b){return distance(a)<distance(b);});
    if(distance(*closest)>.12)return {};
    const auto ahead=std::find_if(closest,path_.poses.end(),[&](const auto& p){return distance(p)>=.18;});
    if(ahead==path_.poses.end()||distance(*ahead)>.30)return {};
    auto endpoint=*ahead;endpoint.header.frame_id=path_.header.frame_id;
    endpoint.pose.orientation=current.pose.orientation;
    const double x=endpoint.pose.position.x-current.pose.position.x;
    const double y=endpoint.pose.position.y-current.pose.position.y;
    const double heading=tf2::getYaw(current.pose.orientation);
    const double speed=std::min(recovery::escapeMaxSpeed,max_x_*speed_scale_)/std::hypot(x,y);
    geometry_msgs::msg::TwistStamped command;command.header=pose.header;
    command.twist.linear.x=speed*(std::cos(heading)*x+std::sin(heading)*y);
    command.twist.linear.y=speed*(-std::sin(heading)*x+std::cos(heading)*y);
    boundCorrection(command.twist);
    const double magnitude=std::hypot(command.twist.linear.x,command.twist.linear.y);
    if(magnitude>recovery::escapeMaxSpeed) {
      command.twist.linear.x*=recovery::escapeMaxSpeed/magnitude;
      command.twist.linear.y*=recovery::escapeMaxSpeed/magnitude;
    }
    if(!prepareCorrection(pose,velocity,command.twist,&endpoint,true,resume_walk))return {};
    return command;
  }
  std::optional<geometry_msgs::msg::PoseStamped> goalStand(
      geometry_msgs::msg::PoseStamped requested,double tolerance,double yaw_tolerance,double heading_error) {
    const auto frame=costmap_->getGlobalFrameID();
    requested.header.stamp=builtin_interfaces::msg::Time();
    auto local=requested;
    if(local.header.frame_id!=frame&&!nav2_util::transformPoseInTargetFrame(requested,local,*tf_,frame))return {};
    auto* map=costmap_->getCostmap();std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    recovery::Grid grid;grid.width=map->getSizeInCellsX();grid.height=map->getSizeInCellsY();
    grid.resolution=map->getResolution();grid.x=map->getOriginX();grid.y=map->getOriginY();
    grid.occupied=254;grid.unknown=255;grid.cells.assign(map->getCharMap(),map->getCharMap()+grid.width*grid.height);
    std::vector<recovery::Point> body;for(const auto& p:costmap_->getRobotFootprint())body.emplace_back(p.x,p.y);
    const double heading=tf2::getYaw(local.pose.orientation);
    // During closing, the stand also fits the remaining yaw correction.
    // An active prealignment finishes its chosen turn before this handoff.
    const bool finishing_turn=!prealigning_&&std::abs(heading_error)<=2*yaw_tolerance;
    const double current_heading=heading-heading_error;
    std::optional<geometry_msgs::msg::PoseStamped> previous;
    if(stand_) {
      auto candidate=*stand_;
      if((candidate.header.frame_id==frame || nav2_util::transformPoseInTargetFrame(
          *stand_,candidate,*tf_,frame)) && recovery::turnFree(grid,body,
          candidate.pose.position.x,candidate.pose.position.y,
          finishing_turn?current_heading:tf2::getYaw(candidate.pose.orientation),
          tf2::getYaw(candidate.pose.orientation)))previous=candidate;
    }
    std::optional<recovery::Point> point;
    double shift=std::numeric_limits<double>::infinity(),stand_heading=heading;
    for(double delta:{0.,-.5*yaw_tolerance,.5*yaw_tolerance}) {
      const auto candidate=recovery::goalStand(grid,body,local.pose.position.x,local.pose.position.y,
          heading+delta,tolerance,finishing_turn?current_heading:heading+delta);
      if(!candidate)continue;
      const double distance=std::hypot(candidate->first-local.pose.position.x,candidate->second-local.pose.position.y);
      if(distance<shift-1e-6){point=candidate;shift=distance;stand_heading=heading+delta;}
    }
    if(!point)return {};
    // Keep an equally good stand steady, but reclaim arrival room when a
    // temporary costmap return clears. A valid cached boundary stand is not
    // necessarily still the best target for stopping inside the goal circle.
    if(previous&&std::hypot(previous->pose.position.x-local.pose.position.x,
        previous->pose.position.y-local.pose.position.y)<=shift+.005)return stand_;
    if(shift>1e-5)RCLCPP_INFO(logger_,"Final stand: %.1f cm from requested centre; original arrival tolerance %.1f cm",
        100*shift,100*tolerance);
    local.pose.position.x=point->first;local.pose.position.y=point->second;
    local.pose.orientation=tf2::toMsg(tf2::Quaternion(0.,0.,std::sin(stand_heading/2),std::cos(stand_heading/2)));
    geometry_msgs::msg::PoseStamped stand;
    if(local.header.frame_id==requested.header.frame_id)stand=local;
    else if(!nav2_util::transformPoseInTargetFrame(local,stand,*tf_,requested.header.frame_id))return {};
    stand.header.stamp=builtin_interfaces::msg::Time();
    return stand;
  }
  void boundCorrection(geometry_msgs::msg::Twist& command) const {
    command.linear.x=std::clamp(command.linear.x,-max_x_*speed_scale_,max_x_*speed_scale_);
    command.linear.y=std::clamp(command.linear.y,-max_y_*speed_scale_,max_y_*speed_scale_);
    const auto limit=[&](double desired,double previous,double a){return std::clamp(desired,previous-a*dt_,previous+a*dt_);};
    command.linear.x=limit(command.linear.x,last_command_.linear.x,ax_);
    command.linear.y=limit(command.linear.y,last_command_.linear.y,ay_);
    command.angular.z=limit(command.angular.z,last_command_.angular.z,aw_);
    // A new external speed limit outranks comfort deceleration. The sweep
    // still includes measured and queued motion while the robot slows down.
    command.linear.x=std::clamp(command.linear.x,-max_x_*speed_scale_,max_x_*speed_scale_);
    command.linear.y=std::clamp(command.linear.y,-max_y_*speed_scale_,max_y_*speed_scale_);
    command.angular.z=std::clamp(command.angular.z,-max_yaw_*speed_scale_,max_yaw_*speed_scale_);
  }
  bool needsPrealignment(geometry_msgs::msg::PoseStamped anchor,
      geometry_msgs::msg::PoseStamped current,geometry_msgs::msg::PoseStamped target,
      bool early_turn,bool& stand_can_turn) {
    const auto frame=costmap_->getGlobalFrameID();
    for(auto* p:{&anchor,&current,&target}) {
      p->header.stamp=builtin_interfaces::msg::Time();
      if(p->header.frame_id!=frame&&!nav2_util::transformPoseInTargetFrame(*p,*p,*tf_,frame))return false;
    }
    auto* map=costmap_->getCostmap();std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    recovery::Grid grid;grid.width=map->getSizeInCellsX();grid.height=map->getSizeInCellsY();
    grid.resolution=map->getResolution();grid.x=map->getOriginX();grid.y=map->getOriginY();
    grid.occupied=254;grid.unknown=255;grid.cells.assign(map->getCharMap(),map->getCharMap()+grid.width*grid.height);
    std::vector<recovery::Point> body;for(const auto& p:costmap_->getRobotFootprint())body.emplace_back(p.x,p.y);
    const double from=tf2::getYaw(current.pose.orientation),to=tf2::getYaw(target.pose.orientation);
    const double x=anchor.pose.position.x,y=anchor.pose.position.y;
    const double gx=target.pose.position.x,gy=target.pose.position.y;
    stand_can_turn=recovery::turnFree(grid,body,gx,gy,from,to);
    if(stand_can_turn)return false;
    if(!recovery::turnFree(grid,body,x,y,from,to)||
       !recovery::translationFree(grid,body,{x,y},{gx,gy},to))return false;
    // Turn before the last forward steps carry the robot into a tight stand.
    if(early_turn)return true;
    // The outer region is observation only. Keep normal tracking while a
    // stop two cells farther ahead still leaves room for the complete turn.
    // Anchor already includes measured reaction and braking displacement.
    const double distance=std::hypot(gx-x,gy-y);
    const double fraction=distance>1e-6?std::min(1.,2*grid.resolution/distance):0.;
    return !recovery::turnFree(grid,body,x+fraction*(gx-x),y+fraction*(gy-y),from,to);
  }
  bool prepareCorrection(const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& measured,geometry_msgs::msg::Twist& command,
      const geometry_msgs::msg::PoseStamped* closing_target=nullptr,bool require_body_clear=false,
      bool require_margin_clear=false) {
    auto current=pose;
    if(current.header.frame_id!=costmap_->getGlobalFrameID()&&!nav2_util::transformPoseInTargetFrame(
        pose,current,*tf_,costmap_->getGlobalFrameID()))return false;
    auto* map=costmap_->getCostmap();std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    recovery::Grid grid;grid.width=map->getSizeInCellsX();grid.height=map->getSizeInCellsY();
    grid.resolution=map->getResolution();grid.x=map->getOriginX();grid.y=map->getOriginY();
    grid.occupied=254;grid.unknown=255;grid.cells.assign(map->getCharMap(),map->getCharMap()+grid.width*grid.height);
    std::vector<recovery::Point> body;
    for(const auto& p:costmap_->getRobotFootprint())body.emplace_back(p.x,p.y);
    const std::array<double,3> start{current.pose.position.x,current.pose.position.y,tf2::getYaw(current.pose.orientation)};
    if(require_body_clear&&!recovery::poseFree(grid,body_,start[0],start[1],start[2]))return false;
    const bool leaving_margin=!recovery::poseFree(grid,body,start[0],start[1],start[2]);
    if(leaving_margin) {
      if(!closing_target||require_margin_clear)return false;
      // Same low-speed receding bounds as the existing raw-point guard.
      command.angular.z=std::clamp(command.angular.z,-.12,.12);
    }
    if(closing_target) {
      auto target=*closing_target;target.header.stamp=builtin_interfaces::msg::Time();
      if(target.header.frame_id!=costmap_->getGlobalFrameID()&&!nav2_util::transformPoseInTargetFrame(
          target,target,*tf_,costmap_->getGlobalFrameID()))return false;
      const double dx=target.pose.position.x-start[0],dy=target.pose.position.y-start[1];
      const double turn=angles::shortest_angular_distance(start[2],tf2::getYaw(target.pose.orientation));
      if(leaving_margin) {
        // This is the complete approach reference, not one short recovery
        // command. Keep its geometry checks independent of escape length.
        if(!recovery::recedingPathFree(grid,body_,body,start[0],start[1],start[2],dx,dy,turn,nullptr,true))return false;
      } else {
      const int samples=std::max({1,int(std::ceil(std::hypot(dx,dy)/std::min(.02,grid.resolution/3))),
                                 int(std::ceil(std::abs(turn)/.05))});
      for(int i=0;i<=samples;++i)
        if(!recovery::poseFree(grid,body,start[0]+dx*i/samples,start[1]+dy*i/samples,start[2]+turn*i/samples))return false;
      }
    }
    const std::array<double,3> requested{command.linear.x,command.linear.y,command.angular.z},acceleration{ax_,ay_,aw_};
    const double radius=costmap_->getLayeredCostmap()->getCircumscribedRadius();
    const double speed=std::max({std::hypot(measured.linear.x,measured.linear.y),
        std::hypot(last_command_.linear.x,last_command_.linear.y),std::hypot(command.linear.x,command.linear.y)});
    const double angular=std::max({std::abs(measured.angular.z),std::abs(last_command_.angular.z),std::abs(command.angular.z)});
    const double step=std::min(.025,grid.resolution/(2*(speed+radius*angular+1e-3)));
    for(const auto& v:{measured,last_command_,command})
      if(!poseCorrectionSweepFree(start,{v.linear.x,v.linear.y,v.angular.z},requested,acceleration,dt_,step,
          [&](double x,double y,double yaw){return leaving_margin?
              recovery::escapePathFree(grid,body_,body,start[0],start[1],start[2],x-start[0],y-start[1],
                  angles::shortest_angular_distance(start[2],yaw),nullptr,true,false):
              recovery::poseFree(grid,body,x,y,yaw);}))return false;
    return true;
  }
  void resetTask() {
    prealigning_=false;prealigned_=false;stopping_=false;
    closing_after_stall_=false;turn_while_walking_=false;last_mppi_command_=last_checked_closing_=false;
    task_started_=std::numeric_limits<double>::quiet_NaN();stand_.reset();ineffective_.reset();
    closing_response_.reset();closing_step_until_=0.;
    have_mean_error_=false;
    resume_until_=0.;
  }
  std::mutex mutex_;
  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core","nav2_core::Controller"};
  nav2_core::Controller::Ptr primary_;
  rclcpp::Logger logger_{rclcpp::get_logger("G1HeadingController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::vector<recovery::Point> body_;
  geometry_msgs::msg::Twist last_command_;
  std::array<double,2> mean_error_{};
  bool have_mean_error_=false;
  IneffectiveCommandWindow ineffective_,closing_response_;
  bool last_checked_closing_=false;
  geometry_msgs::msg::PoseStamped prealign_pose_;
  std::optional<geometry_msgs::msg::PoseStamped> stand_;
  nav_msgs::msg::Path path_;
  double speed_scale_=1.,max_x_=.5,reset_period_=1.,approach_distance_=.6;
  double max_y_=.25,max_yaw_=.5,ax_=.5,ay_=.4,aw_=.5,dt_=.1,goal_distance_=.8;
  double response_time_=.35,min_translation_=.10,min_lateral_=.10;
  double last_time_=-std::numeric_limits<double>::infinity();
  double resume_until_=0.,closing_step_until_=0.;
  double task_started_=std::numeric_limits<double>::quiet_NaN();
  bool is_mppi_=false,prealigning_=false,prealigned_=false,stopping_=false;
  bool last_mppi_command_=false,closing_after_stall_=false,turn_while_walking_=false;
};
}  // namespace g1_navigation
PLUGINLIB_EXPORT_CLASS(g1_navigation::G1HeadingController,nav2_core::Controller)
