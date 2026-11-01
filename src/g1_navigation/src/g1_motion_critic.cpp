#ifdef G1_MPPI_ALIGNMENT
#define XTENSOR_USE_XSIMD
#include <xsimd/xsimd.hpp>
#define XTENSOR_DEFAULT_ALLOCATOR(T) xsimd::aligned_allocator<T, G1_MPPI_ALIGNMENT>
#endif
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <nav2_mppi_controller/critic_function.hpp>
#include <nav2_mppi_controller/tools/utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "precision_control.hpp"

namespace mppi::critics {

// Score candidate motions inside MPPI; never modify the chosen velocity.
class G1MotionCritic final : public CriticFunction {
 public:
  void initialize() override {
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 10.0f, ParameterType::Static);
    get(smooth_weight_, "command_change_weight", .05f, ParameterType::Static);
    get(acc_x_, "linear_acceleration", .5f, ParameterType::Static);
    get(acc_y_, "lateral_acceleration", .4f, ParameterType::Static);
    get(acc_w_, "angular_acceleration", .5f, ParameterType::Static);
    get(near_goal_distance_, "near_goal_distance", 0.5f, ParameterType::Static);
    get(lateral_weight_, "lateral_cost_weight", 0.0f, ParameterType::Static);
    get(lateral_fade_distance_, "lateral_fade_distance", 0.8f, ParameterType::Static);
    get(obstacle_relax_distance_, "obstacle_relax_distance", 0.8f, ParameterType::Static);
    get(cruise_weight_, "cruise_cost_weight", 0.8f, ParameterType::Static);
    auto get_parent = parameters_handler_->getParamGetter(parent_name_);
    get_parent(max_forward_speed_, "vx_max", 0.5f, ParameterType::Static);
    if (!std::isfinite(smooth_weight_) || smooth_weight_ < 0 ||
        !std::isfinite(acc_x_+acc_y_+acc_w_) || std::min({acc_x_,acc_y_,acc_w_}) <= 0 ||
        !std::isfinite(weight_) || weight_ < 0 ||
        !std::isfinite(near_goal_distance_) || near_goal_distance_ <= 0 ||
        !std::isfinite(lateral_weight_) || lateral_weight_ < 0 ||
        !std::isfinite(lateral_fade_distance_) || lateral_fade_distance_ <= near_goal_distance_ ||
        !std::isfinite(obstacle_relax_distance_) || obstacle_relax_distance_ <= 0 ||
        !std::isfinite(cruise_weight_) || cruise_weight_ < 0 ||
        !std::isfinite(max_forward_speed_) || max_forward_speed_ <= 0) {
      throw std::runtime_error("invalid G1 motion critic parameters");
    }
    RCLCPP_INFO(logger_, "G1MotionCritic: precision within %.2f m, clear-path cruise %.3f m/s (weight %.2f); no minimum-motion reward",
                near_goal_distance_,.7f*max_forward_speed_,cruise_weight_);
  }

  void score(CriticData& data) override {
    if (!enabled_ || data.path.x.size() == 0) {
      return;
    }
    const float dt = data.model_dt;
    if (!std::isfinite(dt) || dt <= 0) return;
    const size_t steps = data.state.vx.shape()[1];
    if (steps < 2) return;
    const auto& pose = data.state.pose.pose;
    // Humble's prediction model has no acceleration constraints. Prefer
    // candidate changes that the existing downstream smoother can follow;
    // never clamp the selected command after its collision prediction.
    for (size_t row=0; row<data.costs.size(); ++row) {
      float cost=0, weights=0;
      for (size_t step=1; step<steps; ++step) {
        const float w=std::exp(-static_cast<float>(step)*dt/.5f);
        const float dx=(data.state.vx(row,step)-data.state.vx(row,step-1))/(acc_x_*dt);
        const float dy=(data.state.vy(row,step)-data.state.vy(row,step-1))/(acc_y_*dt);
        const float dw=(data.state.wz(row,step)-data.state.wz(row,step-1))/(acc_w_*dt);
        cost+=w*(dx*dx+dy*dy+dw*dw); weights+=w;
      }
      data.costs(row)+=smooth_weight_*cost/weights;
    }
    if (utils::withinPositionGoalTolerance(near_goal_distance_, pose, data.path)) {
      if (!data.goal_checker || weight_ <= 0) return;
      geometry_msgs::msg::Pose tolerance;
      geometry_msgs::msg::Twist velocity_tolerance;
      if (!data.goal_checker->getTolerances(tolerance, velocity_tolerance) ||
          !std::isfinite(tolerance.position.x) || tolerance.position.x <= 0) return;
      const size_t goal=data.path.x.size()-1;
      const float gx=data.path.x(goal), gy=data.path.y(goal), gyaw=data.path.yaws(goal);
      const double yaw_tolerance=std::abs(tf2::getYaw(tolerance.orientation));
      if (!std::isfinite(yaw_tolerance) || yaw_tolerance <= 0) return;
      // Blend from the MEASURED pose once per optimization cycle. Using each
      // candidate's predicted distance would reward staying away from the goal
      // to avoid the yaw cost. Near the boundary, follow position first instead
      // of suddenly facing the final yaw and walking a curved correction loop.
      const double heading_blend=g1_navigation::goalHeadingBlend(
          std::hypot(gx-pose.position.x,gy-pose.position.y), near_goal_distance_, tolerance.position.x);
      for (size_t row=0; row<data.costs.size(); ++row) {
        double cost=0, weights=0;
        double previous_distance=std::hypot(gx-data.trajectories.x(row,0),gy-data.trajectories.y(row,0));
        double previous_angle=std::abs(std::atan2(std::sin(gyaw-data.trajectories.yaws(row,0)),
                                                 std::cos(gyaw-data.trajectories.yaws(row,0))));
        for (size_t step=1; step<steps; ++step) {
          const double distance=std::hypot(gx-data.trajectories.x(row,step),gy-data.trajectories.y(row,step));
          const double delta=gyaw-data.trajectories.yaws(row,step);
          const double angle=std::atan2(std::sin(delta),std::cos(delta));
          const double w=std::exp(-static_cast<double>(step)*dt/1.0);
          double c=g1_navigation::precisionPoseCost(distance,angle,tolerance.position.x,yaw_tolerance,heading_blend);
          // A walking policy may barely respond to a long sequence of tiny
          // commands. Reward useful closing only while outside the inner band;
          // this remains a soft cost and cannot override a collision score.
          if(previous_distance>.5*tolerance.position.x) {
            const double expected=std::min(.08,(previous_distance-.5*tolerance.position.x)/dt);
            c+=.2*std::max(0.,1.-std::max(0.,(previous_distance-distance)/dt)/std::max(expected,1e-4));
          }
          if(previous_angle>.5*yaw_tolerance) {
            const double expected=std::min(.15,(previous_angle-.5*yaw_tolerance)/dt);
            c+=.2*heading_blend*std::max(0.,1.-std::max(0.,(previous_angle-std::abs(angle))/dt)/std::max(expected,1e-4));
          }
          if (distance < .5*tolerance.position.x && std::abs(angle)<.5*yaw_tolerance) {
            // Rest is desirable only after both XY and yaw have converged.
            c+=.10*(std::hypot(data.state.vx(row,step),data.state.vy(row,step))/.12 +
                       std::abs(data.state.wz(row,step))/.30);
          }
          cost+=w*c; weights+=w;
          previous_distance=distance; previous_angle=std::abs(angle);
        }
        data.costs(row)+=weight_*cost/weights;
      }
      return;
    }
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
    const float natural_scale = std::clamp(clearance / obstacle_relax_distance_, 0.15f, 1.0f);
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
    const float cruise_scale=preview_free && preview>=.3f ?
        g1_navigation::cruisePreferenceScale(clearance,initial_error,
            angle_error(bearing,future_bearing),goal_distance) *
        g1_navigation::steadyCruiseScale(measured_progress,data.state.speed.angular.z,cruise_speed) : 0.f;
    // The first velocity is measured and common to all candidates. Score the
    // predicted velocities immediately after it, with more weight on the next
    // 0.5s: skipping a fixed startup window on every replan can defer moving
    // indefinitely. Acceleration is still bounded by the downstream smoother.
    float total_weight = 0;
    for (size_t step = 1; step < steps; ++step) {
      total_weight += std::exp(-static_cast<float>(step) * dt / 0.5f);
    }
    if (total_weight <= 0 || !std::isfinite(total_weight)) return;
    for (size_t row = 0; row < data.costs.size(); ++row) {
      float lateral = 0, cruise = 0;
      for (size_t step = 1; step < steps; ++step) {
        // Route progress belongs to native PathFollow/Goal critics. Rewarding
        // an absolute speed here also rewarded movement toward an obstacle,
        // and outweighed small differences in its clearance gradient.
        lateral += std::abs(data.state.vy(row, step)) * dt;
        if (cruise_scale>0 && cruise_weight_>0) {
          const float trajectory_error=angle_error(data.trajectories.yaws(row,step),bearing);
          const float progress=data.state.vx(row,step)*std::cos(trajectory_error)+
                               data.state.vy(row,step)*std::sin(trajectory_error);
          const float target_speed=std::min(cruise_speed,
              std::max(0.f,measured_progress)+acc_x_*step*dt);
          cruise+=std::exp(-static_cast<float>(step)*dt/.5f)*
              g1_navigation::cruiseShortfall(progress,target_speed);
        }
      }
      data.costs(row) += natural_scale * lateral_weight_ * lateral_scale * lateral;
      data.costs(row)+=cruise_weight_*cruise_scale*cruise/total_weight;
    }
  }

 private:
  float smooth_weight_ = .05f, acc_x_=.5f, acc_y_=.4f, acc_w_=.5f;
  float weight_ = 10.0f;
  float near_goal_distance_ = 0.5f;
  float lateral_weight_ = 0.0f, lateral_fade_distance_ = 0.8f;
  float obstacle_relax_distance_ = 0.8f;
  float cruise_weight_=0.8f, max_forward_speed_=0.5f;
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::G1MotionCritic, mppi::critics::CriticFunction)
