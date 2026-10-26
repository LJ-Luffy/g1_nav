#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace g1_navigation {
// Hand the final approach to the native controller once. Position noise or
// gait sway near the boundary must not keep restarting path-facing rotations.
struct PathHeadingHandoff {
  // A new short repositioning goal inside the hysteresis band belongs to the
  // native controller too; do not impose two half-turns for an 80 cm return.
  bool approaching = true;
  void reset() { approaching = true; }
  bool allow(double distance, double approach_distance, double hysteresis,
             bool rotation_in_progress) {
    if (distance <= approach_distance) approaching = true;
    else if (distance > approach_distance + hysteresis) approaching = false;
    // Finish an already committed turn before handing over, even if its
    // braking drift crosses the approach boundary. Never replace its target
    // with the final goal's yaw halfway through the turn.
    return rotation_in_progress || !approaching;
  }
};

struct GoalReference {
  std::string frame;
  double x=0, y=0, yaw=0;
};
inline bool sameGoalReference(const GoalReference& a, const GoalReference& b) {
  const double angle=b.yaw-a.yaw;
  return a.frame==b.frame && std::hypot(a.x-b.x,a.y-b.y)<=1e-5 &&
      std::abs(std::atan2(std::sin(angle),std::cos(angle)))<=1e-5;
}
// Explicit per-instance handoff from the path controller. An odom-frame
// endpoint moves when map->odom is corrected, even for the SAME Action goal.
// No process-wide shared state or additional ROS subscriber is needed.
class GoalReferenceConsumer {
 public:
  virtual ~GoalReferenceConsumer()=default;
  virtual void setGoalReference(const GoalReference& reference)=0;
};
// A continuous interval, not a counter of successful (possibly stale) samples.
struct ArrivalWindow {
  double began = std::numeric_limits<double>::quiet_NaN();
  double previous = std::numeric_limits<double>::quiet_NaN();
  void reset() { began = previous = std::numeric_limits<double>::quiet_NaN(); }
  bool update(bool valid, double now, double duration) {
    if (!valid || !std::isfinite(now) || (std::isfinite(previous) &&
        (now < previous || now - previous > .25))) began = std::numeric_limits<double>::quiet_NaN();
    previous = now;
    if (!valid || !std::isfinite(now)) return false;
    if (!std::isfinite(began)) began = now;
    return now - began >= duration;
  }
};

// Target an inner band, leaving room for physical stopping drift. This is a
// soft rollout objective: collision checking and the user's outer tolerance
// retain their original meaning.
inline double precisionPoseCost(double distance, double angle, double xy_tolerance,
                                double yaw_tolerance) {
  return std::max(0., distance - .5 * xy_tolerance) / std::max(.10, 2 * xy_tolerance) +
         .5 * std::max(0., std::abs(angle) - .5 * yaw_tolerance) /
         std::max(.20, 2 * yaw_tolerance);
}
}
