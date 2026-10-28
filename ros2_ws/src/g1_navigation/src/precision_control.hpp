#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace g1_navigation {
template<class Fits>
inline bool goalRotationNeedsRoom(double current,double target,Fits fits) {
  // Even the exact final footprint may need a small offset inside the user's
  // XY tolerance. It still needs its large turn BEFORE entering that tight spot.
  const double turn=std::atan2(std::sin(target-current),std::cos(target-current));
  const int steps=std::max(1,int(std::ceil(std::abs(turn)/.05)));
  for(int i=0;i<=steps;++i)if(!fits(current+turn*i/steps))return true;
  return false;
}
inline double finalYawSpeed(double error,double current,double dt,double maximum,
                            double acceleration,double tolerance) {
  const double stopping=std::sqrt(2*acceleration*std::max(0.,std::abs(error)-.5*tolerance));
  const double desired=std::copysign(std::min(maximum,stopping),error);
  return std::clamp(desired,current-acceleration*dt,current+acceleration*dt);
}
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
  // Controller and checker must use the SAME current pose/goal transform.
  // Invalidate at the beginning of every cycle, then supply current errors.
  virtual void setGoalError(double distance,double yaw_error)=0;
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
inline double goalHeadingBlend(double current_distance, double approach_distance,
                               double xy_tolerance) {
  const double inner = std::max(.10, 2 * xy_tolerance);
  if (approach_distance <= inner) return 1.;
  return std::clamp((approach_distance-current_distance)/(approach_distance-inner), 0., 1.);
}

inline double precisionPoseCost(double distance, double angle, double xy_tolerance,
                                double yaw_tolerance, double heading_weight=1.) {
  return std::max(0., distance - .5 * xy_tolerance) / std::max(.10, 2 * xy_tolerance) +
         .5 * heading_weight * std::max(0., std::abs(angle) - .5 * yaw_tolerance) /
         std::max(.20, 2 * yaw_tolerance);
}

// A bounded preference, not a minimum velocity. Fade it out before a bend,
// obstacle or final approach so slow sideways/reverse avoidance remains valid.
inline double cruisePreferenceScale(double clearance, double heading_error,
                                    double path_bend, double goal_distance) {
  const auto blend = [](double value, double low, double high) {
    const double t=std::clamp((value-low)/(high-low),0.,1.);
    return t*t*(3.-2.*t);
  };
  return blend(clearance,.4,.8) * (1.-blend(std::abs(heading_error),.10,.26)) *
      (1.-blend(std::abs(path_bend),.10,.35)) * blend(goal_distance,.8,1.4);
}

inline double cruiseShortfall(double progress_speed, double target_speed) {
  if (target_speed<=0.) return 0.;
  return std::clamp(1.-progress_speed/target_speed,0.,1.);
}

inline double steadyCruiseScale(double progress_speed, double yaw_rate, double target_speed) {
  if (target_speed<=0.) return 0.;
  const auto blend=[](double value,double low,double high) {
    const double t=std::clamp((value-low)/(high-low),0.,1.);
    return t*t*(3.-2.*t);
  };
  // Assist established straight walking, not gait startup or steering.
  return blend(progress_speed,.4*target_speed,.8*target_speed) *
      (1.-blend(std::abs(yaw_rate),.05,.15));
}
}
