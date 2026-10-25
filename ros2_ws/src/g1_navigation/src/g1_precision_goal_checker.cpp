#include <cmath>
#include <limits>
#include <stdexcept>
#include <nav2_core/goal_checker.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "precision_control.hpp"

namespace g1_navigation {
class G1PrecisionGoalChecker final : public nav2_core::GoalChecker, public GoalReferenceConsumer {
 public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
      const std::string& name, const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {
    auto node = parent.lock();
    if (!node) throw std::runtime_error("Goal checker node expired");
    clock_ = node->get_clock();
    logger_ = node->get_logger();
    const auto read = [&](const std::string& key, double value) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, rclcpp::ParameterValue(value));
      return node->get_parameter(name + "." + key).as_double();
    };
    xy_ = read("xy_goal_tolerance", .1); yaw_ = read("yaw_goal_tolerance", .15);
    linear_ = read("trans_stopped_velocity", .02); angular_ = read("rot_stopped_velocity", .03);
    duration_ = read("settle_time", .8);
    for (double value : {xy_, yaw_, linear_, angular_, duration_})
      if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Invalid arrival tolerance");
    reset();
  }
  // Humble calls reset() on EVERY replacement path, including normal replans.
  // Defer the decision until the controller identifies the original endpoint.
  // Controllers without this handoff still get conservative ordinary reset.
  void reset() override { reset_pending_=true; }
  void setGoalReference(const GoalReference& reference) override {
    if (!have_reference_ || !sameGoalReference(reference_,reference)) window_.reset();
    reference_=reference;have_reference_=true;reset_pending_=false;
  }
  bool isGoalReached(const geometry_msgs::msg::Pose& query, const geometry_msgs::msg::Pose& goal,
      const geometry_msgs::msg::Twist& velocity) override {
    if (reset_pending_) { window_.reset(); reset_pending_=false; }
    // Use the freshly transformed goal for the actual error, NEVER as task
    // identity. Map corrections must still invalidate an out-of-range pose.
    const double angle = tf2::getYaw(query.orientation) - tf2::getYaw(goal.orientation);
    const bool valid = std::hypot(query.position.x - goal.position.x,
        query.position.y - goal.position.y) <= xy_ &&
        std::abs(std::atan2(std::sin(angle), std::cos(angle))) <= yaw_ &&
        std::hypot(velocity.linear.x, velocity.linear.y) <= linear_ &&
        std::abs(velocity.angular.z) <= angular_;
    const bool reached=window_.update(valid, clock_->now().seconds(), duration_);
    if(reached && !reported_) {
      RCLCPP_INFO(logger_,"目标位姿已达标，连续停稳确认完成：位置误差 %.1f cm，朝向误差 %.1f deg",
          100*std::hypot(query.position.x-goal.position.x,query.position.y-goal.position.y),
          180/M_PI*std::abs(std::atan2(std::sin(angle),std::cos(angle))));
    }
    reported_=reached;
    return reached;
  }
  bool getTolerances(geometry_msgs::msg::Pose& pose, geometry_msgs::msg::Twist& velocity) override {
    const double ignored = std::numeric_limits<double>::lowest();
    pose.position.x = pose.position.y = xy_; pose.position.z = ignored;
    pose.orientation = tf2::toMsg(tf2::Quaternion(0, 0, std::sin(yaw_ / 2), std::cos(yaw_ / 2)));
    velocity.linear.x = velocity.linear.y = linear_; velocity.linear.z = ignored;
    velocity.angular.x = velocity.angular.y = ignored; velocity.angular.z = angular_;
    return true;
  }
 private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("precision_goal_checker")};
  ArrivalWindow window_;
  GoalReference reference_;
  bool have_reference_=false, reset_pending_=true, reported_=false;
  double xy_ = .1, yaw_ = .15, linear_ = .02, angular_ = .03, duration_ = .8;
};
}
PLUGINLIB_EXPORT_CLASS(g1_navigation::G1PrecisionGoalChecker, nav2_core::GoalChecker)
