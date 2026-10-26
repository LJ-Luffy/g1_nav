#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

#include <angles/angles.h>
#include <nav2_core/exceptions.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>
#include <nav2_costmap_2d/costmap_filters/filter_values.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_util/robot_utils.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "precision_control.hpp"

namespace g1_navigation {

// The selected native controller chooses every translating command. This shim aligns the body
// with a forward point on the path when the heading error is large and rotation
// is safe. It does not replace the goal checker or the final requested heading.
class G1HeadingController final : public nav2_core::Controller {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                 std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    const auto node = parent.lock();
    if (!node) throw std::runtime_error("G1 controller node expired");
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    tf_buffer_ = tf;
    costmap_ros_ = costmap;
    const auto read = [&](const std::string& key, double fallback) {
      nav2_util::declare_parameter_if_not_declared(
          node, name + "." + key, rclcpp::ParameterValue(fallback));
      return node->get_parameter(name + "." + key).as_double();
    };
    enter_angle_ = read("heading_align_threshold", 0.70);
    exit_angle_ = read("heading_release_threshold", 0.26);
    lookahead_ = read("heading_lookahead", 0.60);
    goal_distance_ = read("goal_heading_distance", 0.80);
    max_yaw_ = read("wz_max", 0.50);
    configured_max_x_ = read("vx_max", 0.50);
    yaw_accel_ = read("heading_angular_acceleration", 0.50);
    x_accel_ = read("heading_linear_acceleration", 0.50);
    y_accel_ = read("heading_lateral_acceleration", 0.40);
    reset_period_ = read("reset_period", 1.0);
    approach_distance_ = read("precision_approach_distance", .6);
    dt_ = 1.0 / node->get_parameter("controller_frequency").as_double();
    for (double value : {enter_angle_, exit_angle_, lookahead_, goal_distance_,
                         max_yaw_, yaw_accel_, x_accel_, y_accel_, dt_, reset_period_, approach_distance_}) {
      if (!std::isfinite(value) || value <= 0) {
        throw std::runtime_error("G1 heading parameters must be finite and positive");
      }
    }
    if (exit_angle_ >= enter_angle_ || enter_angle_ > M_PI || goal_distance_ < lookahead_) {
      throw std::runtime_error("invalid G1 heading thresholds or goal distance");
    }
    RCLCPP_INFO(logger_, "G1 heading alignment: enter %.0f deg, release %.0f deg, goal %.2f m",
                enter_angle_ * 180 / M_PI, exit_angle_ * 180 / M_PI, goal_distance_);
    // Load the native controller through pluginlib. Linking its exported plugin
    // class into this library would interfere with factory ownership on reload.
    nav2_util::declare_parameter_if_not_declared(node, name + ".primary_controller",
        rclcpp::ParameterValue(std::string("nav2_mppi_controller::MPPIController")));
    const auto type = node->get_parameter(name + ".primary_controller").as_string();
    if (type != "nav2_mppi_controller::MPPIController" &&
        type != "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController") {
      throw std::runtime_error("Unsupported G1 local controller");
    }
    primary_ = primary_loader_.createUniqueInstance(type);
    is_mppi_ = type == "nav2_mppi_controller::MPPIController";
    primary_->configure(parent, name, tf, costmap);
  }

  void activate() override {
    aligning_ = false;
    heading_handoff_.reset();
    goal_alignment_attempted_ = false;
    goal_hold_ = false;
    last_command_ = geometry_msgs::msg::Twist();
    last_command_time_ = -std::numeric_limits<double>::infinity();
    primary_->activate();
  }

  void deactivate() override { primary_->deactivate(); }

  void cleanup() override {
    primary_->cleanup();
    primary_.reset();
    path_.poses.clear();
    aligning_ = false;
    heading_handoff_.reset();
    goal_alignment_attempted_ = false;
  }

  void setSpeedLimit(const double& limit, const bool& percentage) override {
    std::lock_guard<std::mutex> lock(path_mutex_);
    speed_scale_ = limit == nav2_costmap_2d::NO_SPEED_LIMIT ? 1.0 :
        std::clamp(percentage ? limit / 100.0 : limit / configured_max_x_, 0.0, 1.0);
    primary_->setSpeedLimit(limit, percentage);
  }

  void setPlan(const nav_msgs::msg::Path& path) override {
    std::lock_guard<std::mutex> lock(path_mutex_);
    if (!path_.poses.empty() && !path.poses.empty()) {
      const auto& previous = path_.poses.back().pose;
      const auto& next = path.poses.back().pose;
      if (!sameGoalReference({path_.header.frame_id,previous.position.x,previous.position.y,
                             tf2::getYaw(previous.orientation)},
                            {path.header.frame_id,next.position.x,next.position.y,
                             tf2::getYaw(next.orientation)})) {
        aligning_ = false;
        heading_handoff_.reset();
        goal_alignment_attempted_ = false;
        goal_hold_ = false;
        mppi_until_ = 0.0;
      }
    }
    path_ = path;
    // Preserve the alignment phase across the normal 1 Hz replans.
    primary_->setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* goal_checker) override {
    std::lock_guard<std::mutex> lock(path_mutex_);
    const double now = clock_->now().seconds();
    if (auto* arrival=dynamic_cast<GoalReferenceConsumer*>(goal_checker);
        arrival && !path_.poses.empty()) {
      const auto& goal=path_.poses.back().pose;
      arrival->setGoalReference({path_.header.frame_id,goal.position.x,goal.position.y,
                                tf2::getYaw(goal.orientation)});
    }
    if (speed_scale_ <= 0.0) {
      geometry_msgs::msg::TwistStamped stopped;
      stopped.header = pose.header;
      remember(stopped.twist, now);
      return stopped;
    }
    if (now - last_command_time_ > reset_period_ || now < last_command_time_) {
      aligning_ = false;
      last_command_ = velocity;
    }
    double desired_heading = 0.0;
    // Limit the optimizer's prediction itself, not only its selected output.
    // Humble setSpeedLimit scales vx/vy/wz together; retain enough angular
    // range for a large final turn, then reduce it smoothly as yaw converges.
    if (is_mppi_ && !path_.poses.empty()) {
      geometry_msgs::msg::PoseStamped robot = pose;
      if (robot.header.frame_id != path_.header.frame_id &&
          !nav2_util::transformPoseInTargetFrame(pose, robot, *tf_buffer_, path_.header.frame_id))
        throw nav2_core::PlannerException("Cannot transform precision goal frame");
      const auto& goal = path_.poses.back().pose;
      const double distance = std::hypot(goal.position.x-robot.pose.position.x,
                                         goal.position.y-robot.pose.position.y);
      const double yaw = std::abs(angles::shortest_angular_distance(
          tf2::getYaw(robot.pose.orientation), tf2::getYaw(goal.orientation)));
      const double approach = distance >= approach_distance_ ? 1.0 :
          std::clamp(std::max(distance / approach_distance_, std::min(.6,yaw/.8)), .40, 1.0);
      primary_->setSpeedLimit(100.0 * std::min(speed_scale_, approach), true);
      geometry_msgs::msg::Pose tolerance;
      geometry_msgs::msg::Twist stopped;
      if (goal_checker && goal_checker->getTolerances(tolerance, stopped)) {
        const double yaw_tolerance = std::abs(tf2::getYaw(tolerance.orientation));
        // Once centred, request rest so the goal checker can verify actual
        // standstill. Release the hold on drift; never latch XY as "done".
        if (distance > .9*tolerance.position.x || yaw > .9*yaw_tolerance) goal_hold_ = false;
        else if (distance <= .65*tolerance.position.x && yaw <= .65*yaw_tolerance) goal_hold_ = true;
        if (goal_hold_) {
          geometry_msgs::msg::TwistStamped command; command.header=pose.header;
          remember(command.twist,now); return command;
        }
      }
    }
    const double error = pathHeadingError(pose, desired_heading);
    if (now >= mppi_until_ && std::isfinite(error) &&
        std::abs(error) > (aligning_ ? exit_angle_ : enter_angle_)) {
      geometry_msgs::msg::TwistStamped command;
      command.header = pose.header;
      command.twist.angular.z = nextYaw(error, last_command_.angular.z, dt_);
      auto* map = costmap_ros_->getCostmap();
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
      if (rotationIsSafe(pose, velocity, error, command.twist.angular.z)) {
        if (!aligning_) {
          committed_heading_ = desired_heading;
          turn_direction_ = std::copysign(1.0, error);
          RCLCPP_INFO(logger_, "Aligning body with path (heading error %.0f deg)",
                      error * 180 / M_PI);
        }
        aligning_ = true;
        remember(command.twist, now);
        return command;
      }
      // A blocked rotation must not trap the robot: let collision-aware Omni
      // MPPI choose a translation or a smaller turn to find room.
      RCLCPP_DEBUG(logger_, "Full rotation sweep blocked; passing to Omni MPPI");
      mppi_until_ = now + 1.0;
    }
    if (aligning_) mppi_until_ = now + 1.0;
    aligning_ = false;
    geometry_msgs::msg::TwistStamped command;
    try {
      command = primary_->computeVelocityCommands(pose, velocity, goal_checker);
    } catch (const nav2_core::PlannerException&) {
      throw;
    } catch (const std::runtime_error& error) {
      // Humble MPPI reports a temporary lack of collision-free samples as
      // runtime_error, but ControllerServer's bounded zero-velocity retry only
      // catches PlannerException. Preserve that retry instead of immediately
      // aborting the action and clearing both costmaps on a single bad cycle.
      throw nav2_core::PlannerException(std::string("MPPI: ") + error.what());
    }
    remember(command.twist, now);
    return command;
  }

 private:
  double pathHeadingError(const geometry_msgs::msg::PoseStamped& pose, double& desired_heading) {
    if (path_.poses.size() < 2) return std::numeric_limits<double>::quiet_NaN();
    geometry_msgs::msg::PoseStamped robot = pose;
    if (robot.header.frame_id != path_.header.frame_id &&
        !nav2_util::transformPoseInTargetFrame(pose, robot, *tf_buffer_, path_.header.frame_id)) {
      throw nav2_core::PlannerException("Cannot transform robot pose to heading path frame");
    }
    const auto& p = robot.pose.position;
    const auto& goal = path_.poses.back().pose.position;
    const double distance=std::hypot(goal.x-p.x,goal.y-p.y);
    if (!heading_handoff_.allow(distance, goal_distance_, .5 * lookahead_, aligning_)) {
      // Native MPPI/RPP owns the ordinary final approach. Only pre-align for
      // a geometrically constrained dock: the current body orientation would
      // overlap furniture AT the goal, whereas the requested orientation fits.
      // This is a single attempt per goal, never a competing repeated yaw loop.
      const double goal_heading = tf2::getYaw(path_.poses.back().pose.orientation);
      const double final_error = angles::shortest_angular_distance(
          tf2::getYaw(robot.pose.orientation), goal_heading);
      if (is_mppi_ && !goal_alignment_attempted_ && distance >= .25 &&
          distance <= goal_distance_ && std::abs(final_error) > enter_angle_ &&
          clock_->now().seconds() >= mppi_until_ &&
          goalNeedsPrealignment(pose)) {
        goal_alignment_attempted_ = true;
        desired_heading = goal_heading;
        return final_error;
      }
      return std::numeric_limits<double>::quiet_NaN();
    }
    // Keep one turn direction through normal replans. Otherwise a nearby
    // symmetric detour can move the lookahead across +/-pi every half second.
    if (aligning_) {
      desired_heading = committed_heading_;
      double error = angles::shortest_angular_distance(tf2::getYaw(robot.pose.orientation), desired_heading);
      if (error * turn_direction_ < 0 && std::abs(error) > M_PI_2) error += turn_direction_ * 2 * M_PI;
      return error;
    }
    size_t nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path_.poses.size(); ++i) {
      const auto& point = path_.poses[i].pose.position;
      const double distance = std::hypot(point.x - p.x, point.y - p.y);
      if (distance < best) { best = distance; nearest = i; }
    }
    double length = 0;
    size_t target = nearest;
    while (target + 1 < path_.poses.size() && length < lookahead_) {
      const auto& a = path_.poses[target].pose.position;
      const auto& b = path_.poses[++target].pose.position;
      length += std::hypot(b.x - a.x, b.y - a.y);
    }
    const auto& point = path_.poses[target].pose.position;
    if (std::hypot(point.x - p.x, point.y - p.y) < 1e-3) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    desired_heading = std::atan2(point.y - p.y, point.x - p.x);
    return angles::shortest_angular_distance(tf2::getYaw(robot.pose.orientation), desired_heading);
  }

  double nextYaw(double error, double current, double dt) const {
    // Start braking before handing back to MPPI, rather than overshooting the
    // release angle at full angular speed. Both signs use the same calculation.
    const double speed = std::min(max_yaw_ * speed_scale_, std::sqrt(
        2 * yaw_accel_ * std::max(0.0, std::abs(error) - exit_angle_)));
    const double desired = std::copysign(speed, error);
    return std::clamp(desired, current - yaw_accel_ * dt, current + yaw_accel_ * dt);
  }

  bool goalNeedsPrealignment(const geometry_msgs::msg::PoseStamped& pose) const {
    geometry_msgs::msg::PoseStamped goal = path_.poses.back(), robot = pose;
    goal.header = path_.header;
    goal.header.stamp = {};
    const auto frame = costmap_ros_->getGlobalFrameID();
    if ((goal.header.frame_id != frame && !nav2_util::transformPoseInTargetFrame(
            goal, goal, *tf_buffer_, frame)) ||
        (robot.header.frame_id != frame && !nav2_util::transformPoseInTargetFrame(
            pose, robot, *tf_buffer_, frame))) {
      throw nav2_core::PlannerException("Cannot transform docking footprint frame");
    }
    auto* map = costmap_ros_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    const double x = goal.pose.position.x, y = goal.pose.position.y;
    return footprintIsFree(x, y, tf2::getYaw(goal.pose.orientation)) &&
        !footprintIsFree(x, y, tf2::getYaw(robot.pose.orientation));
  }

  bool footprintIsFree(double x, double y, double yaw) const {
    auto* map = costmap_ros_->getCostmap();
    const auto footprint = costmap_ros_->getRobotFootprint();
    if (footprint.size() < 3) return false;
    std::vector<geometry_msgs::msg::Point> oriented;
    nav2_costmap_2d::transformFootprint(x, y, yaw, footprint, oriented);
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D*> checker(map);
    if (checker.footprintCost(oriented) >= nav2_costmap_2d::LETHAL_OBSTACLE) return false;
    unsigned int min_x = map->getSizeInCellsX(), min_y = map->getSizeInCellsY();
    unsigned int max_x = 0, max_y = 0;
    for (const auto& vertex : oriented) {
      unsigned int mx, my;
      if (!map->worldToMap(vertex.x, vertex.y, mx, my)) return false;
      min_x = std::min(min_x, mx); min_y = std::min(min_y, my);
      max_x = std::max(max_x, mx); max_y = std::max(max_y, my);
    }
    // Edge checks alone can miss a lethal/unknown cell entirely inside the
    // rectangle. Check interior cell centres as well, without treating the
    // inflation ring as an actual obstacle.
    for (unsigned int mx = min_x; mx <= max_x; ++mx) {
      for (unsigned int my = min_y; my <= max_y; ++my) {
        if (map->getCost(mx, my) < nav2_costmap_2d::LETHAL_OBSTACLE) continue;
        double wx, wy;
        map->mapToWorld(mx, my, wx, wy);
        bool inside = false;
        for (size_t i = 0, j = oriented.size() - 1; i < oriented.size(); j = i++) {
          const auto& a = oriented[i]; const auto& b = oriented[j];
          if ((a.y > wy) != (b.y > wy) &&
              wx < (b.x - a.x) * (wy - a.y) / (b.y - a.y) + a.x) inside = !inside;
        }
        if (inside) return false;
      }
    }
    return true;
  }

  bool rotationIsSafe(const geometry_msgs::msg::PoseStamped& pose,
                      const geometry_msgs::msg::Twist& velocity,
                      double error, double command_yaw) const {
    const auto worst = [](double measured, double requested) {
      return std::abs(measured) > std::abs(requested) ? measured : requested;
    };
    double vx = worst(velocity.linear.x, last_command_.linear.x);
    double vy = worst(velocity.linear.y, last_command_.linear.y);
    double wz = worst(velocity.angular.z, command_yaw);
    double x = pose.pose.position.x, y = pose.pose.position.y;
    double yaw = tf2::getYaw(pose.pose.orientation);
    const double target_yaw = yaw + error;
    const double radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
    // Keep swept edge/centre motion below half a cell between checks.
    const double step = std::min({0.05, dt_, costmap_ros_->getCostmap()->getResolution() /
                                 (2 * (std::hypot(vx, vy) + radius * max_yaw_ + 1e-3))});
    const double horizon = 2 * M_PI / max_yaw_ + 2 * max_yaw_ / yaw_accel_ +
                           std::max(std::abs(vx) / x_accel_, std::abs(vy) / y_accel_) + 2;
    bool braking = false;
    const auto approach_zero = [](double v, double amount) {
      return std::copysign(std::max(0.0, std::abs(v) - amount), v);
    };
    for (double t = 0; t <= horizon; t += step) {
      if (!footprintIsFree(x, y, yaw)) return false;
      const double remaining = target_yaw - yaw;
      braking = braking || std::abs(remaining) <= exit_angle_;
      if (braking && std::abs(wz) < 1e-4 && std::hypot(vx, vy) < 1e-4) return true;
      x += (vx * std::cos(yaw) - vy * std::sin(yaw)) * step;
      y += (vx * std::sin(yaw) + vy * std::cos(yaw)) * step;
      yaw += wz * step;
      vx = approach_zero(vx, x_accel_ * step);
      vy = approach_zero(vy, y_accel_ * step);
      wz = braking ? approach_zero(wz, yaw_accel_ * step) : nextYaw(remaining, wz, step);
    }
    return false;
  }

  void remember(const geometry_msgs::msg::Twist& command, double now) {
    last_command_ = command;
    last_command_time_ = now;
  }

  std::mutex path_mutex_;
  pluginlib::ClassLoader<nav2_core::Controller> primary_loader_{"nav2_core", "nav2_core::Controller"};
  nav2_core::Controller::Ptr primary_;
  rclcpp::Logger logger_{rclcpp::get_logger("G1HeadingController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav_msgs::msg::Path path_;
  geometry_msgs::msg::Twist last_command_;
  double last_command_time_ = -std::numeric_limits<double>::infinity();
  bool aligning_ = false;
  PathHeadingHandoff heading_handoff_;
  bool goal_alignment_attempted_ = false;
  bool is_mppi_ = false, goal_hold_ = false;
  double approach_distance_ = .6;
  double enter_angle_ = 0.70, exit_angle_ = 0.26, lookahead_ = 0.60, goal_distance_ = 0.80;
  double max_yaw_ = 0.50, yaw_accel_ = 0.50, x_accel_ = 0.50, y_accel_ = 0.40, dt_ = 0.10;
  double reset_period_ = 1.0;
  double committed_heading_ = 0.0, mppi_until_ = 0.0, speed_scale_ = 1.0, configured_max_x_ = 0.5;
  double turn_direction_ = 1.0;
};
}  // namespace g1_navigation

PLUGINLIB_EXPORT_CLASS(g1_navigation::G1HeadingController, nav2_core::Controller)
