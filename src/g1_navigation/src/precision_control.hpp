#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>

namespace g1_navigation {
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
  // A closer free-space stopping target may tighten this cycle's bound;
  // it never enlarges the configured arrival circle.
  virtual void setGoalError(double distance,double yaw_error,
      double position_tolerance=std::numeric_limits<double>::infinity())=0;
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

// Report one stall per stationary episode. A normal replan keeps the window.
struct IneffectiveCommandWindow {
  ArrivalWindow window;
  std::array<double,3> anchor{};
  bool have_anchor=false,used=false;
  void reset() {window.reset();have_anchor=used=false;}
  bool update(double now,const std::array<double,3>& pose,
      const std::array<double,3>& requested,const std::array<double,3>& measured,
      bool tracking,bool near_goal=false,double weak_speed=.06,double dwell=2.) {
    if(!tracking||!std::isfinite(now)) {reset();return false;}
    for(const auto& values:{pose,requested,measured})
      for(double v:values)if(!std::isfinite(v)){reset();return false;}
    if(std::isfinite(window.previous)&&(now<window.previous||now-window.previous>.25))reset();
    const double turn=pose[2]-anchor[2];
    if(!have_anchor||std::hypot(pose[0]-anchor[0],pose[1]-anchor[1])>.02||
       std::abs(std::atan2(std::sin(turn),std::cos(turn)))>.06) {
      reset();anchor=pose;have_anchor=true;
    }
    const double speed=std::hypot(requested[0],requested[1]);
    // Two weak lateral/forward components can add up to more than .06 m/s
    // at a goal without producing a step. Trust the measured response here.
    const bool ineffective=(near_goal||(speed<=weak_speed&&std::abs(requested[2])<=.08))&&
        (speed>.005||std::abs(requested[2])>.01)&&
        std::hypot(measured[0],measured[1])<.02&&std::abs(measured[2])<.05;
    if(window.update(ineffective,now,dwell)&&!used){used=true;return true;}
    return false;
  }
};

// Predict one controller/transport reaction interval and a full stop. The
// caller supplies the actual padded footprint check, including unknown cells.
// Check measured, queued and proposed velocities separately at the call site.
template<class Fits>
inline bool poseCorrectionSweepFree(std::array<double,3> pose,
    std::array<double,3> velocity,const std::array<double,3>& requested,
    const std::array<double,3>& acceleration,double reaction,double step,Fits fits) {
  if(!(reaction>0&&step>0)||!std::isfinite(reaction+step))return false;
  for(const auto& values:{pose,velocity,requested})
    for(double value:values)if(!std::isfinite(value))return false;
  for(double a:acceleration)if(!std::isfinite(a)||a<=0)return false;
  const double horizon=2*reaction+std::max({std::abs(velocity[0])/acceleration[0],
      std::abs(velocity[1])/acceleration[1],std::abs(velocity[2])/acceleration[2],
      std::abs(requested[0])/acceleration[0],std::abs(requested[1])/acceleration[1],
      std::abs(requested[2])/acceleration[2]})+step;
  if(!std::isfinite(horizon)||horizon>10.)return false;
  for(double t=0;t<=horizon+step/2;t+=step) {
    if(!fits(pose[0],pose[1],pose[2]))return false;
    const auto before=velocity;
    for(size_t i=0;i<3;++i) {
      const double target=t<reaction?velocity[i]:(t<2*reaction?requested[i]:0.);
      velocity[i]+=std::clamp(target-velocity[i],-acceleration[i]*step,acceleration[i]*step);
    }
    const double vx=(before[0]+velocity[0])/2,vy=(before[1]+velocity[1])/2;
    const double wz=(before[2]+velocity[2])/2,angle=pose[2]+wz*step/2;
    pose[0]+=(vx*std::cos(angle)-vy*std::sin(angle))*step;
    pose[1]+=(vx*std::sin(angle)+vy*std::cos(angle))*step;pose[2]+=wz*step;
  }
  return true;
}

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
