#ifdef G1_MPPI_ALIGNMENT
#define XTENSOR_USE_XSIMD
#include <xsimd/xsimd.hpp>
#define XTENSOR_DEFAULT_ALLOCATOR(T) xsimd::aligned_allocator<T, G1_MPPI_ALIGNMENT>
#endif
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

#include <nav2_mppi_controller/critic_function.hpp>
#include <nav2_mppi_controller/tools/utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include "moving_obstacles.hpp"
#include "precision_control.hpp"

namespace mppi::critics {

// Score candidate motions inside MPPI; never modify the chosen velocity.
class G1MotionCritic final : public CriticFunction {
 public:
  void initialize() override {
    auto get = parameters_handler_->getParamGetter(name_);
    get(smooth_weight_, "command_change_weight", .05f, ParameterType::Static);
    get(acc_x_, "linear_acceleration", .5f, ParameterType::Static);
    get(acc_y_, "lateral_acceleration", .4f, ParameterType::Static);
    get(acc_w_, "angular_acceleration", .5f, ParameterType::Static);
    get(near_goal_distance_, "near_goal_distance", 0.5f, ParameterType::Static);
    get(lateral_weight_, "lateral_cost_weight", 0.0f, ParameterType::Static);
    get(lateral_fade_distance_, "lateral_fade_distance", 0.8f, ParameterType::Static);
    get(obstacle_relax_distance_, "obstacle_relax_distance", 0.8f, ParameterType::Static);
    get(cruise_weight_, "cruise_cost_weight", 0.8f, ParameterType::Static);
    get(moving_weight_, "moving_obstacle_weight", 22.0f, ParameterType::Static);
    auto get_parent = parameters_handler_->getParamGetter(parent_name_);
    get_parent(max_forward_speed_, "vx_max", 0.5f, ParameterType::Static);
    if (!std::isfinite(smooth_weight_) || smooth_weight_ < 0 ||
        !std::isfinite(acc_x_+acc_y_+acc_w_) || std::min({acc_x_,acc_y_,acc_w_}) <= 0 ||
        !std::isfinite(near_goal_distance_) || near_goal_distance_ <= 0 ||
        !std::isfinite(lateral_weight_) || lateral_weight_ < 0 ||
        !std::isfinite(lateral_fade_distance_) || lateral_fade_distance_ <= near_goal_distance_ ||
        !std::isfinite(obstacle_relax_distance_) || obstacle_relax_distance_ <= 0 ||
        !std::isfinite(cruise_weight_) || cruise_weight_ < 0 ||
        !std::isfinite(moving_weight_) || moving_weight_ < 0 ||
        !std::isfinite(max_forward_speed_) || max_forward_speed_ <= 0) {
      throw std::runtime_error("invalid G1 motion critic parameters");
    }
    RCLCPP_INFO(logger_, "G1MotionCritic: native goal scoring within %.2f m, clear-path cruise %.3f m/s (weight %.2f)",
                near_goal_distance_,.7f*max_forward_speed_,cruise_weight_);
    approved_sub_=parent_.lock()->create_subscription<geometry_msgs::msg::TwistStamped>(
        "/cmd_vel_safe",rclcpp::QoS(1),[this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          const auto& v=msg->twist;
          std::lock_guard<std::mutex> lock(approved_mutex_);
          approved_stamp_=0;
          if(msg->header.frame_id!="base_footprint" ||
             !std::isfinite(v.linear.x+v.linear.y+v.angular.z))return;
          approved_={float(v.linear.x),float(v.linear.y),float(v.angular.z)};
          approved_stamp_=rclcpp::Time(msg->header.stamp).nanoseconds();
        });
    if (moving_weight_>0.f) {
      cloud_sub_=parent_.lock()->create_subscription<sensor_msgs::msg::PointCloud2>(
          "/livox/obstacle_marking_points",rclcpp::SensorDataQoS().keep_last(1),
          [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud){observe(*cloud);});
    }
  }

  void score(CriticData& data) override {
    if (!enabled_ || data.path.x.size() == 0) {
      return;
    }
    const float dt = data.model_dt;
    if (!std::isfinite(dt) || dt <= 0) return;
    const size_t steps = data.state.vx.shape()[1];
    if (steps < 2) return;
    // All candidates share the horizon. Compute its weights once per score,
    // rather than evaluating exponentials in every trajectory/axis pass.
    std::vector<float> temporal_weights(steps);
    float total_weight=0.f;
    for(size_t step=1;step<steps;++step) {
      temporal_weights[step]=std::exp(-static_cast<float>(step)*dt/.5f);
      total_weight+=temporal_weights[step];
    }
    if(total_weight<=0.f || !std::isfinite(total_weight))return;
    std::array<float,3> previous{};bool have_previous=false;
    {
      std::lock_guard<std::mutex> lock(approved_mutex_);
      const double age=(parent_.lock()->now().nanoseconds()-approved_stamp_)*1e-9;
      have_previous=approved_stamp_>0 && age>=0 && age<=2*dt;
      previous=approved_;
    }
    const auto& pose = data.state.pose.pose;
    std::vector<g1_navigation::MovingObstacle> moving;
    double age=0.;
    {
      std::lock_guard<std::mutex> lock(moving_mutex_);
      robot_={float(pose.position.x),float(pose.position.y)};
      have_pose_=true;
      age=parent_.lock()->now().seconds()-observed_at_;
      if (age>=0.&&age<=.35) moving=observed_;
    }
    // Humble's prediction model has no acceleration constraints. Prefer
    // candidate changes that the existing downstream smoother can follow;
    // never clamp the selected command after its collision prediction.
    for (size_t row=0; row<data.costs.size(); ++row) {
      float cost=0;
      for (size_t step=1; step<steps; ++step) {
        const float w=temporal_weights[step];
        // Across optimizer cycles, continue from what the shared output gate
        // actually approved, rather than gait sway in measured odometry.
        // This is a soft preference; collision and goal costs still choose.
        const bool first=step==1 && have_previous;
        const float dx=(data.state.vx(row,step)-(first?previous[0]:data.state.vx(row,step-1)))/(acc_x_*dt);
        const float dy=(data.state.vy(row,step)-(first?previous[1]:data.state.vy(row,step-1)))/(acc_y_*dt);
        const float dw=(data.state.wz(row,step)-(first?previous[2]:data.state.wz(row,step-1)))/(acc_w_*dt);
        cost+=w*(dx*dx+dy*dy+dw*dw);
      }
      data.costs(row)+=smooth_weight_*cost/total_weight;
    }
    // Native GoalCritic and GoalAngleCritic handle the complete final pose.
    // Extra position-normalized costs can pull the robot back to a bench before
    // its yaw is aligned, undoing a successful checked escape. Do not add a
    // second terminal objective on top of the native goal critics.
    if (utils::withinPositionGoalTolerance(near_goal_distance_, pose, data.path)) return;
    // Natural-walking preferences are soft objectives. Near a real obstacle,
    // permit a slow lateral escape instead of rewarding forward speed/turning
    // so strongly that the optimizer alternates between incompatible choices.
    float clearance = obstacle_relax_distance_;
    const float radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
    const double resolution = costmap_->getResolution();
    const int range = static_cast<int>(std::ceil((clearance + radius) / resolution));
    unsigned int cx, cy;
    if (costmap_->worldToMap(pose.position.x, pose.position.y, cx, cy)) {
      for (int x = std::max(0, static_cast<int>(cx) - range);
           x <= std::min(static_cast<int>(costmap_->getSizeInCellsX()) - 1, static_cast<int>(cx) + range); ++x) {
        for (int y = std::max(0, static_cast<int>(cy) - range);
             y <= std::min(static_cast<int>(costmap_->getSizeInCellsY()) - 1, static_cast<int>(cy) + range); ++y) {
          if (costmap_->getCost(x, y) < nav2_costmap_2d::LETHAL_OBSTACLE) continue;
          double wx, wy;
          costmap_->mapToWorld(x, y, wx, wy);
          clearance = std::min(clearance, static_cast<float>(std::hypot(wx - pose.position.x,
                                                                     wy - pose.position.y) - radius));
        }
      }
    }
    // Keep normal transit forward, but let actual near-obstacle clearance
    // relax the extra lateral preference fully. A fixed minimum penalty can
    // otherwise discourage the short side-step needed at a bench corner.
    float natural_scale = std::clamp(clearance / obstacle_relax_distance_, 0.0f, 1.0f);
    const float goal_distance = std::hypot(data.path.x(data.path.x.size() - 1) - pose.position.x,
                                           data.path.y(data.path.y.size() - 1) - pose.position.y);
    const float lateral_scale = std::clamp((goal_distance - near_goal_distance_) /
                                           (lateral_fade_distance_ - near_goal_distance_), 0.0f, 1.0f);
    // Use a nearby forward path point, rather than the final goal bearing,
    // which would incorrectly reward turning into the inside of a corner.
    size_t target = 0;
    float best = std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < data.path.x.size(); ++i) {
      const float distance = std::hypot(data.path.x(i) - pose.position.x,
                                        data.path.y(i) - pose.position.y);
      if (distance < best) { best = distance; target = i; }
    }
    const size_t closest=target;
    float length = 0;
    while (target + 1 < data.path.x.size() && length < 0.6f) {
      length += std::hypot(data.path.x(target + 1) - data.path.x(target),
                            data.path.y(target + 1) - data.path.y(target));
      ++target;
    }
    const float bearing = std::atan2(data.path.y(target) - pose.position.y,
                                     data.path.x(target) - pose.position.x);
    struct Forecast { size_t step; float x,y,clearance_sq; };
    std::vector<Forecast> forecasts;
    const float forward_x=std::cos(bearing),forward_y=std::sin(bearing);
    bool crossing=false;
    float passing_side=0.f,closest_crossing=1.65f;
    for (const auto& obstacle:moving) {
      const float separation=radius+obstacle.radius+.14f;
      for (size_t step=1;step<steps && step*dt<=1.6f;step+=2) {
        const float t=age+(step+1)*dt;
        const float x=obstacle.x+obstacle.vx*t,y=obstacle.y+obstacle.vy*t;
        const float dx=x-pose.position.x,dy=y-pose.position.y;
        const float along=dx*forward_x+dy*forward_y;
        const float across=-dx*forward_y+dy*forward_x;
        if (along>-.18f&&along<1.65f&&std::abs(across)<separation) {
          crossing=true;
          const float side_speed=-obstacle.vx*forward_y+obstacle.vy*forward_x;
          if (along>.12f&&along<closest_crossing&&std::abs(side_speed)>.16f) {
            closest_crossing=along;
            passing_side=std::copysign(1.f,-side_speed);
          }
        }
        forecasts.push_back({step,x,y,separation*separation});
      }
    }
    if (crossing) {
      natural_scale*=.25f;
      RCLCPP_INFO_THROTTLE(logger_,*parent_.lock()->get_clock(),2000,
          "Moving obstacle crosses the route preview; scoring earlier lateral clearance");
    }
    // Pass behind the moving object when the available side has room. The
    // ordinary footprint and moving clearance scores still compare every
    // candidate; the lane preference helps choose an arc over stepping back.
    if (passing_side!=0.f) {
      for (float fraction:{.35f,.70f,1.f}) {
        const float wx=pose.position.x+fraction*(.44f*forward_x-.38f*passing_side*forward_y);
        const float wy=pose.position.y+fraction*(.44f*forward_y+.38f*passing_side*forward_x);
        unsigned mx,my;
        if (!costmap_->worldToMap(wx,wy,mx,my)||
            costmap_->getCost(mx,my)>=nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
          passing_side=0.f;
          break;
        }
      }
    }
    const size_t passing_step=std::min(steps-1,size_t(1.3f/dt));
    const auto angle_error = [](float from, float to) {
      return std::atan2(std::sin(to - from), std::cos(to - from));
    };
    const float initial_error = angle_error(tf2::getYaw(pose.orientation), bearing);
    size_t ahead=target;
    float preview=0;
    bool preview_free=true;
    while (ahead+1<data.path.x.size() && preview<.6f) {
      preview+=std::hypot(data.path.x(ahead+1)-data.path.x(ahead),
                          data.path.y(ahead+1)-data.path.y(ahead));
      ++ahead;
    }
    for (size_t i=closest;i<=ahead;++i) {
      unsigned int mx,my;
      if (!costmap_->worldToMap(data.path.x(i),data.path.y(i),mx,my) ||
          costmap_->getCost(mx,my)>=nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        preview_free=false;break;
      }
    }
    const float future_bearing=std::atan2(data.path.y(ahead)-data.path.y(target),
                                         data.path.x(ahead)-data.path.x(target));
    // 70% of the configured cap is a soft cruise target (0.35 m/s at 0.5).
    // Use signed progress along the path; sideways motion or walking backward
    // must not satisfy a forward cruise preference. Ramp the target from the
    // measured speed, rather than rewarding an unrealizable startup jump.
    const float cruise_speed=.7f*max_forward_speed_;
    const float measured_progress=data.state.speed.linear.x*std::cos(initial_error)+
                                   data.state.speed.linear.y*std::sin(initial_error);
    const float cruise_scale=preview_free && preview>=.3f && !crossing ?
        g1_navigation::cruisePreferenceScale(clearance,initial_error,
            angle_error(bearing,future_bearing),goal_distance) *
        g1_navigation::steadyCruiseScale(measured_progress,data.state.speed.angular.z,cruise_speed) : 0.f;
    // The first velocity is measured and common to all candidates. Score the
    // predicted velocities immediately after it, with more weight on the next
    // 0.5s: skipping a fixed startup window on every replan can defer moving
    // indefinitely. Acceleration is still bounded by the downstream smoother.
    for (size_t row = 0; row < data.costs.size(); ++row) {
      float lateral = 0, cruise = 0;
      for (size_t step = 1; step < steps; ++step) {
        // Route progress belongs to native PathFollow/Goal critics. Rewarding
        // an absolute speed here also rewarded movement toward an obstacle,
        // and outweighed small differences in its clearance gradient.
        // Receding-horizon alignment must improve the NEXT motion, not only
        // promise to stop crabbing at the end of each new prediction. Reuse
        // the existing 0.5 s command/cruise weighting; keep the same total
        // cost for a constant lateral speed over the prediction horizon.
        lateral += temporal_weights[step] *
                   std::abs(data.state.vy(row, step)) * dt;
        if (cruise_scale>0 && cruise_weight_>0) {
          const float trajectory_error=angle_error(data.trajectories.yaws(row,step),bearing);
          const float progress=data.state.vx(row,step)*std::cos(trajectory_error)+
                               data.state.vy(row,step)*std::sin(trajectory_error);
          const float target_speed=std::min(cruise_speed,
              std::max(0.f,measured_progress)+acc_x_*step*dt);
          cruise+=temporal_weights[step]*
              g1_navigation::cruiseShortfall(progress,target_speed);
        }
      }
      data.costs(row) += natural_scale * lateral_weight_ * lateral_scale *
                        lateral * (steps-1)/total_weight;
      data.costs(row)+=cruise_weight_*cruise_scale*cruise/total_weight;
      float conflict=0.f;
      for (const auto& future:forecasts) {
        conflict=std::max(conflict,g1_navigation::movingClearanceCost(
            data.trajectories.x(row,future.step),data.trajectories.y(row,future.step),
            future.x,future.y,future.clearance_sq));
      }
      data.costs(row)+=moving_weight_*conflict;
      if (passing_side!=0.f) {
        const float dx=data.trajectories.x(row,passing_step)-pose.position.x;
        const float dy=data.trajectories.y(row,passing_step)-pose.position.y;
        const float side=passing_side*(-dx*forward_y+dy*forward_x);
        const float progress=dx*forward_x+dy*forward_y;
        const float lateral_shortfall=std::clamp(1.f-side/.30f,0.f,2.f);
        const float progress_shortfall=std::clamp(1.f-progress/.28f,0.f,2.f);
        data.costs(row)+=5.f*lateral_shortfall*lateral_shortfall+2.f*progress_shortfall*progress_shortfall;
      }
    }
  }

 private:
  void observe(const sensor_msgs::msg::PointCloud2& cloud) {
    if (cloud.header.frame_id!=costmap_ros_->getGlobalFrameID()) return;
    const double stamp=rclcpp::Time(cloud.header.stamp).seconds();
    g1_navigation::ObstacleMotion::XY robot;
    {
      std::lock_guard<std::mutex> lock(moving_mutex_);
      if (!have_pose_) return;
      robot=robot_;
    }
    std::vector<g1_navigation::ObstacleMotion::XY> points;
    points.reserve(cloud.width);
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"x"),y(cloud,"y");
    for (auto end=x.end();x!=end;++x,++y) points.push_back({*x,*y});
    auto observed=motion_.update(stamp,robot,points);
    std::lock_guard<std::mutex> lock(moving_mutex_);
    observed_at_=stamp;
    observed_=std::move(observed);
  }

  std::mutex approved_mutex_;
  std::array<float,3> approved_{};int64_t approved_stamp_=0;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr approved_sub_;
  std::mutex moving_mutex_;
  g1_navigation::ObstacleMotion motion_;
  g1_navigation::ObstacleMotion::XY robot_{};
  std::vector<g1_navigation::MovingObstacle> observed_;
  double observed_at_=0.;
  bool have_pose_=false;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  float smooth_weight_ = .05f, acc_x_=.5f, acc_y_=.4f, acc_w_=.5f;
  float near_goal_distance_ = 0.5f;
  float lateral_weight_ = 0.0f, lateral_fade_distance_ = 0.8f;
  float obstacle_relax_distance_ = 0.8f;
  float cruise_weight_=0.8f, max_forward_speed_=0.5f;
  float moving_weight_=22.0f;
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::G1MotionCritic, mppi::critics::CriticFunction)
