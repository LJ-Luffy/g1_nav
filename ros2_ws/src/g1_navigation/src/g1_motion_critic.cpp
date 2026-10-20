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

namespace mppi::critics {

// Score candidate motions inside MPPI; never modify the chosen velocity.
class G1MotionCritic final : public CriticFunction {
 public:
  void initialize() override {
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 10.0f, ParameterType::Static);
    get(minimum_speed_, "minimum_speed", 0.12f, ParameterType::Static);
    get(near_goal_distance_, "near_goal_distance", 0.5f, ParameterType::Static);
    get(lateral_weight_, "lateral_cost_weight", 0.0f, ParameterType::Static);
    get(lateral_fade_distance_, "lateral_fade_distance", 0.8f, ParameterType::Static);
    get(turning_speed_, "heading_rotation_speed", 0.0f, ParameterType::Static);
    get(obstacle_relax_distance_, "obstacle_relax_distance", 0.8f, ParameterType::Static);
    if (!std::isfinite(weight_) || weight_ < 0 ||
        !std::isfinite(minimum_speed_) || minimum_speed_ < 0 ||
        !std::isfinite(near_goal_distance_) || near_goal_distance_ <= 0 ||
        !std::isfinite(lateral_weight_) || lateral_weight_ < 0 ||
        !std::isfinite(lateral_fade_distance_) || lateral_fade_distance_ <= near_goal_distance_ ||
        !std::isfinite(turning_speed_) || turning_speed_ < 0 ||
        !std::isfinite(obstacle_relax_distance_) || obstacle_relax_distance_ <= 0) {
      throw std::runtime_error("invalid G1 motion critic parameters");
    }
    RCLCPP_INFO(logger_, "G1MotionCritic: useful speed %.3f m/s, goal-closing score within %.2f m",
                minimum_speed_, near_goal_distance_);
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
    if (utils::withinPositionGoalTolerance(near_goal_distance_, pose, data.path)) {
      // Switching this critic completely off at 50 cm produced ineffective
      // 2-3 cm/s commands outside the actual 10 cm arrival tolerance. Penalise
      // lack of useful XY closing until a rollout reaches that tolerance.
      // Once XY is inside, native GoalAngle/GoalChecker retain yaw control.
      // This is a cost INSIDE MPPI, never a second velocity controller or a
      // minimum-speed clamp; collision/constraint costs still apply in full.
      if (!data.goal_checker || minimum_speed_ <= 0 || weight_ <= 0) return;
      geometry_msgs::msg::Pose tolerance;
      geometry_msgs::msg::Twist velocity_tolerance;
      if (!data.goal_checker->getTolerances(tolerance, velocity_tolerance) ||
          !std::isfinite(tolerance.position.x) || tolerance.position.x <= 0) return;
      const size_t goal = data.path.x.size()-1;
      const float gx=data.path.x(goal), gy=data.path.y(goal), radius=tolerance.position.x;
      const float initial_distance=std::hypot(gx-pose.position.x, gy-pose.position.y);
      if (initial_distance <= radius) return;
      for (size_t row=0; row<data.costs.size(); ++row) {
        float previous=std::hypot(gx-data.trajectories.x(row,0),gy-data.trajectories.y(row,0));
        float penalty=0, weights=0;
        for (size_t step=1; step<steps && previous>radius; ++step) {
          const float distance=std::hypot(gx-data.trajectories.x(row,step),gy-data.trajectories.y(row,step));
          const float useful_speed=std::max(0.f,(previous-distance)/dt);
          const float expected_speed=std::min(minimum_speed_,(previous-radius)/dt);
          const float weight=std::exp(-static_cast<float>(step)*dt/.5f);
          penalty+=weight*std::max(0.f,1.f-useful_speed/std::max(expected_speed,1e-4f));
          weights+=weight; previous=distance;
        }
        if (weights>0) data.costs(row)+=weight_*penalty/weights;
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
      float penalty = 0, lateral = 0;
      for (size_t step = 1; step < steps; ++step) {
        float speed = std::hypot(data.state.vx(row, step), data.state.vy(row, step));
        if (turning_speed_ > 0 && std::abs(initial_error) > 0.26f &&
            std::abs(angle_error(data.trajectories.yaws(row, step), bearing)) < std::abs(initial_error)) {
          const float useful_yaw = std::max(0.0f, std::copysign(1.0f, initial_error) *
                                                 data.state.wz(row, step));
          // Only a turn that reduces path-heading error counts as progress;
          // arbitrary spinning cannot escape the ineffective-motion penalty.
          speed = std::max(speed, minimum_speed_ * useful_yaw / turning_speed_);
        }
        if (minimum_speed_ > 0 && weight_ > 0) {
          penalty += std::exp(-static_cast<float>(step) * dt / 0.5f) *
                     std::max(0.0f, 1.0f - speed / minimum_speed_);
        }
        lateral += std::abs(data.state.vy(row, step)) * dt;
      }
      data.costs(row) += natural_scale * (weight_ * penalty / total_weight +
                                         lateral_weight_ * lateral_scale * lateral);
    }
  }

 private:
  float weight_ = 10.0f, minimum_speed_ = 0.12f;
  float near_goal_distance_ = 0.5f;
  float lateral_weight_ = 0.0f, lateral_fade_distance_ = 0.8f, turning_speed_ = 0.0f;
  float obstacle_relax_distance_ = 0.8f;
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::G1MotionCritic, mppi::critics::CriticFunction)
