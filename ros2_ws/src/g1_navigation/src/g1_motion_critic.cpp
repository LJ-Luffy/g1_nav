#include <algorithm>
#include <cmath>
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
    if (!std::isfinite(weight_) || weight_ < 0 ||
        !std::isfinite(minimum_speed_) || minimum_speed_ < 0 ||
        !std::isfinite(near_goal_distance_) || near_goal_distance_ <= 0) {
      throw std::runtime_error("invalid G1 motion critic parameters");
    }
    RCLCPP_INFO(logger_, "G1MotionCritic: candidate speed %.3f m/s, disabled within %.2f m of goal",
                minimum_speed_, near_goal_distance_);
  }

  void score(CriticData& data) override {
    if (!enabled_ || minimum_speed_ == 0 || weight_ == 0 || data.path.x.size() == 0 ||
        utils::withinPositionGoalTolerance(near_goal_distance_, data.state.pose.pose, data.path)) {
      return;
    }
    const float dt = data.model_dt;
    if (!std::isfinite(dt) || dt <= 0) return;
    const size_t steps = data.state.vx.shape()[1];
    if (steps < 2) return;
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
      float penalty = 0;
      for (size_t step = 1; step < steps; ++step) {
        const float speed = std::hypot(data.state.vx(row, step), data.state.vy(row, step));
        penalty += std::exp(-static_cast<float>(step) * dt / 0.5f) *
                   std::max(0.0f, 1.0f - speed / minimum_speed_);
      }
      data.costs(row) += weight_ * penalty / total_weight;
    }
  }

 private:
  float weight_ = 10.0f, minimum_speed_ = 0.12f;
  float near_goal_distance_ = 0.5f;
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::G1MotionCritic, mppi::critics::CriticFunction)
