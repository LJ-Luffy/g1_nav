#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>

#include <angles/angles.h>
#include <nav2_core/controller.hpp>
#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/costmap_filters/filter_values.hpp>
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
    dt_=1./node->get_parameter("controller_frequency").as_double();
    for(double value:{max_x_,max_y_,max_yaw_,ax_,ay_,aw_,dt_,reset_period_,approach_distance_,goal_distance_})
      if(!std::isfinite(value)||value<=0)throw std::runtime_error("Invalid G1 controller parameter");
    nav2_util::declare_parameter_if_not_declared(node,name+".primary_controller",
        rclcpp::ParameterValue(std::string("nav2_mppi_controller::MPPIController")));
    const auto type=node->get_parameter(name+".primary_controller").as_string();
    if(type!="nav2_mppi_controller::MPPIController"&&
       type!="nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")
      throw std::runtime_error("Unsupported G1 local controller");
    primary_=loader_.createUniqueInstance(type);is_mppi_=type=="nav2_mppi_controller::MPPIController";
    primary_->configure(parent,name,tf,costmap);
    RCLCPP_INFO(logger_,"Native path and turn control; checked coupled XY/yaw correction in the final 15 cm");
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
    if(now<last_time_||now-last_time_>reset_period_) {resetTask();last_command_=velocity;}
    last_time_=now;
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
      dx=std::cos(heading)*ex+std::sin(heading)*ey;dy=-std::sin(heading)*ex+std::cos(heading)*ey;
      angle=angles::shortest_angular_distance(heading,tf2::getYaw(goal.orientation));
      yaw=std::abs(angle);if(arrival)arrival->setGoalError(distance,angle);
    }
    const auto zero=[&]() {geometry_msgs::msg::TwistStamped command;command.header=pose.header;last_command_=command.twist;return command;};
    if(speed_scale_<=0.)return zero();
    if(is_mppi_&&!path_.poses.empty()) {
      const double approach=distance>=approach_distance_?1.:
          std::clamp(std::max(distance/approach_distance_,std::min(.6,yaw/.8)),.40,1.);
      primary_->setSpeedLimit(100.*std::min(speed_scale_,approach),true);
      geometry_msgs::msg::Pose tolerance;geometry_msgs::msg::Twist stopped;
      if(checker&&checker->getTolerances(tolerance,stopped)) {
        // Keep the requested endpoint as the arrival reference. Only the
        // closing command aims at a nearby stand when its centre cannot fit.
        if(distance<=goal_distance_)stand_=goalStand(path_.poses.back(),tolerance.position.x);
        const auto& target=stand_?*stand_:path_.poses.back();
        const double yaw_tolerance=std::abs(tf2::getYaw(tolerance.orientation));
        if(prealigning_&&yaw<=.5*yaw_tolerance) {prealigning_=false;prealigned_=true;}
        if(!prealigned_&&!prealigning_&&distance<=goal_distance_&&distance>tolerance.position.x&&
            yaw>2*yaw_tolerance&&rotationNeedsRoom(target,pose)) {
          prealign_pose_=pose;
          // Hold the predicted stopping position rather than pulling back to
          // the position at which a moving robot first entered this region.
          const double heading=tf2::getYaw(pose.pose.orientation);
          const auto stopping=[&](double v,double a){return v*dt_+v*std::abs(v)/(2*a);};
          const double sx=stopping(velocity.linear.x,ax_),sy=stopping(velocity.linear.y,ay_);
          prealign_pose_.pose.position.x+=std::cos(heading)*sx-std::sin(heading)*sy;
          prealign_pose_.pose.position.y+=std::sin(heading)*sx+std::cos(heading)*sy;
          prealigning_=!rotationNeedsRoom(prealign_pose_,pose,angle);
          if(prealigning_)RCLCPP_INFO_THROTTLE(logger_,*clock_,2000,
              "Tight goal: align with XY drift feedback before entering the constrained stand");
        }
        if(prealigning_) {
          geometry_msgs::msg::TwistStamped correction;correction.header=pose.header;
          const double heading=tf2::getYaw(pose.pose.orientation);
          const double ex=prealign_pose_.pose.position.x-pose.pose.position.x;
          const double ey=prealign_pose_.pose.position.y-pose.pose.position.y;
          correction.twist.linear.x=std::clamp(1.5*(std::cos(heading)*ex+std::sin(heading)*ey),-.12,.12);
          correction.twist.linear.y=std::clamp(1.5*(-std::sin(heading)*ex+std::cos(heading)*ey),-.12,.12);
          correction.twist.angular.z=std::copysign(std::min(max_yaw_*speed_scale_,
              std::sqrt(2*aw_*std::max(0.,yaw-.5*yaw_tolerance))),angle);
          boundCorrection(correction.twist);
          if(correctionSafe(pose,velocity,correction.twist)) {last_command_=correction.twist;return correction;}
          prealigning_=false;
        }
        const bool inside=distance<=tolerance.position.x&&yaw<=std::abs(tf2::getYaw(tolerance.orientation));
        // The goal checker owns the continuous stopped interval. Once the
        // measured pose leaves tolerance, resume feedback on this cycle.
        if(inside)return zero();
        // A few cm/s of MPPI sample averaging may never activate a walking
        // step. Restore bounded closing only when already facing the target;
        // keep yaw feedback active so stance drift cannot accumulate.
        if(distance<=.15&&distance>.5*tolerance.position.x&&
            yaw<=2*std::abs(tf2::getYaw(tolerance.orientation))) {
          if(stand_) {
            auto robot=pose;
            if(robot.header.frame_id!=stand_->header.frame_id && !nav2_util::transformPoseInTargetFrame(
                pose,robot,*tf_,stand_->header.frame_id))throw nav2_core::PlannerException("Cannot transform closing stand");
            const double h=tf2::getYaw(robot.pose.orientation);
            const double ex=stand_->pose.position.x-robot.pose.position.x,ey=stand_->pose.position.y-robot.pose.position.y;
            dx=std::cos(h)*ex+std::sin(h)*ey;dy=-std::sin(h)*ex+std::cos(h)*ey;
          }
          const double closing_distance=std::hypot(dx,dy);
          if(closing_distance<1e-8)return zero();
          // Brake for the measured closing motion, rather than assuming the
          // robot is stationary until its pose crosses the tolerance boundary.
          const double closing=std::max(0.,(dx*velocity.linear.x+dy*velocity.linear.y)/closing_distance);
          const double acceleration=std::min(ax_,ay_);
          const double remaining=distance-.5*tolerance.position.x-
              closing*dt_-closing*closing/(2*acceleration);
          const double speed=std::min({.08,max_x_*speed_scale_,
              std::sqrt(2*acceleration*std::max(0.,remaining))});
          geometry_msgs::msg::TwistStamped correction;correction.header=pose.header;
          correction.twist.linear.x=speed*dx/closing_distance;correction.twist.linear.y=speed*dy/closing_distance;
          correction.twist.linear.y=std::clamp(correction.twist.linear.y,-max_y_*speed_scale_,max_y_*speed_scale_);
          correction.twist.angular.z=std::clamp(1.5*angle,-max_yaw_*speed_scale_,max_yaw_*speed_scale_);
          boundCorrection(correction.twist);
          if(correctionSafe(pose,velocity,correction.twist)) {
            RCLCPP_INFO_THROTTLE(logger_,*clock_,3000,
                "Checked final position correction: error %.1f cm, yaw %.1f deg",100*distance,180/M_PI*angle);
            last_command_=correction.twist;return correction;
          }
        }
      }
    }
    try {auto command=primary_->computeVelocityCommands(pose,velocity,checker);last_command_=command.twist;return command;}
    catch(const nav2_core::PlannerException&) {throw;}
    catch(const std::runtime_error& e) {throw nav2_core::PlannerException(std::string("MPPI: ")+e.what());}
  }
 private:
  std::optional<geometry_msgs::msg::PoseStamped> goalStand(
      geometry_msgs::msg::PoseStamped requested,double tolerance) {
    const auto frame=costmap_->getGlobalFrameID();
    requested.header.stamp=builtin_interfaces::msg::Time();
    auto local=requested;
    if(local.header.frame_id!=frame&&!nav2_util::transformPoseInTargetFrame(requested,local,*tf_,frame))return {};
    auto* map=costmap_->getCostmap();std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    recovery::Grid grid;grid.width=map->getSizeInCellsX();grid.height=map->getSizeInCellsY();
    grid.resolution=map->getResolution();grid.x=map->getOriginX();grid.y=map->getOriginY();
    grid.occupied=254;grid.unknown=255;grid.cells.assign(map->getCharMap(),map->getCharMap()+grid.width*grid.height);
    std::vector<recovery::Point> body;for(const auto& p:costmap_->getRobotFootprint())body.emplace_back(p.x,p.y);
    if(stand_) {
      auto previous=*stand_;
      if((previous.header.frame_id==frame || nav2_util::transformPoseInTargetFrame(
          *stand_,previous,*tf_,frame)) && recovery::poseFree(grid,body,
          previous.pose.position.x,previous.pose.position.y,tf2::getYaw(previous.pose.orientation)))return stand_;
    }
    const auto point=recovery::goalStand(grid,body,local.pose.position.x,local.pose.position.y,
        tf2::getYaw(local.pose.orientation),tolerance);
    if(!point)return {};
    const double shift=std::hypot(point->first-local.pose.position.x,point->second-local.pose.position.y);
    if(shift>1e-5)RCLCPP_INFO(logger_,"Final stand: %.1f cm from requested centre; original arrival tolerance %.1f cm",
        100*shift,100*tolerance);
    local.pose.position.x=point->first;local.pose.position.y=point->second;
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
  bool rotationNeedsRoom(geometry_msgs::msg::PoseStamped anchor,
      const geometry_msgs::msg::PoseStamped& pose,double turn=std::numeric_limits<double>::quiet_NaN()) {
    auto current=pose;
    const auto frame=costmap_->getGlobalFrameID();
    if(anchor.header.frame_id!=frame) {
      anchor.header.stamp.sec=0;anchor.header.stamp.nanosec=0;
      if(!nav2_util::transformPoseInTargetFrame(anchor,anchor,*tf_,frame))return true;
    }
    if(current.header.frame_id!=frame&&!nav2_util::transformPoseInTargetFrame(pose,current,*tf_,frame))return true;
    const double start=tf2::getYaw(current.pose.orientation);
    if(!std::isfinite(turn))turn=angles::shortest_angular_distance(start,tf2::getYaw(anchor.pose.orientation));
    auto* map=costmap_->getCostmap();std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    recovery::Grid grid;grid.width=map->getSizeInCellsX();grid.height=map->getSizeInCellsY();
    grid.resolution=map->getResolution();grid.x=map->getOriginX();grid.y=map->getOriginY();
    grid.occupied=254;grid.unknown=255;grid.cells.assign(map->getCharMap(),map->getCharMap()+grid.width*grid.height);
    std::vector<recovery::Point> body;for(const auto& p:costmap_->getRobotFootprint())body.emplace_back(p.x,p.y);
    const int n=std::max(1,int(std::ceil(std::abs(turn)/.05)));
    for(int i=0;i<=n;++i)
      if(!recovery::poseFree(grid,body,anchor.pose.position.x,anchor.pose.position.y,start+turn*i/n))return true;
    return false;
  }
  bool correctionSafe(const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& measured,const geometry_msgs::msg::Twist& command) {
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
    const std::array<double,3> requested{command.linear.x,command.linear.y,command.angular.z},acceleration{ax_,ay_,aw_};
    const double radius=costmap_->getLayeredCostmap()->getCircumscribedRadius();
    const double speed=std::max({std::hypot(measured.linear.x,measured.linear.y),
        std::hypot(last_command_.linear.x,last_command_.linear.y),std::hypot(command.linear.x,command.linear.y)});
    const double angular=std::max({std::abs(measured.angular.z),std::abs(last_command_.angular.z),std::abs(command.angular.z)});
    const double step=std::min(.025,grid.resolution/(2*(speed+radius*angular+1e-3)));
    for(const auto& v:{measured,last_command_,command})
      if(!poseCorrectionSweepFree(start,{v.linear.x,v.linear.y,v.angular.z},requested,acceleration,dt_,step,
          [&](double x,double y,double yaw){return recovery::poseFree(grid,body,x,y,yaw);}))return false;
    return true;
  }
  void resetTask() {prealigning_=false;prealigned_=false;stand_.reset();}
  std::mutex mutex_;
  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core","nav2_core::Controller"};
  nav2_core::Controller::Ptr primary_;
  rclcpp::Logger logger_{rclcpp::get_logger("G1HeadingController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  geometry_msgs::msg::Twist last_command_;
  geometry_msgs::msg::PoseStamped prealign_pose_;
  std::optional<geometry_msgs::msg::PoseStamped> stand_;
  nav_msgs::msg::Path path_;
  double speed_scale_=1.,max_x_=.5,reset_period_=1.,approach_distance_=.6;
  double max_y_=.25,max_yaw_=.5,ax_=.5,ay_=.4,aw_=.5,dt_=.1,goal_distance_=.8;
  double last_time_=-std::numeric_limits<double>::infinity();
  bool is_mppi_=false,prealigning_=false,prealigned_=false;
};
}  // namespace g1_navigation
PLUGINLIB_EXPORT_CLASS(g1_navigation::G1HeadingController,nav2_core::Controller)
