#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

namespace g1_navigation {

struct MovingObstacle {
  float x, y, vx, vy, radius;
};

// Compact clusters in registered odom scans. Broad walls are left to the
// costmap. Two consecutive displacement estimates must agree before a
// compact cluster can contribute a velocity to the trajectory scores.
class ObstacleMotion {
 public:
  using XY=std::array<float,2>;

  std::vector<MovingObstacle> update(double stamp,XY robot,const std::vector<XY>& points) {
    const double dt=stamp-last_stamp_;
    if (dt==0.) return moving_;
    if (dt<0.||dt>.28) previous_.clear();
    last_stamp_=stamp;
    auto current=clusters(robot,points);
    std::vector<bool> matched(previous_.size());
    moving_.clear();
    for (auto& object:current) {
      size_t match=previous_.size();
      float error=std::min(.38,.10+1.7*std::max(dt,0.));
      for (size_t i=0;i<previous_.size();++i) {
        if (matched[i]) continue;
        const auto& old=previous_[i];
        if (std::abs(object.radius-old.radius)>.12f) continue;
        const float predicted=std::hypot(object.x-old.x-old.vx*dt,object.y-old.y-old.vy*dt);
        if (predicted<error) {match=i;error=predicted;}
      }
      if (match==previous_.size()) continue;
      matched[match]=true;
      const auto& old=previous_[match];
      const float vx=(object.x-old.x)/dt,vy=(object.y-old.y)/dt;
      const float speed=std::hypot(vx,vy),old_speed=std::hypot(old.vx,old.vy);
      if (speed<.17f||speed>1.65f) continue;
      object.vx=vx;object.vy=vy;
      if (old_speed>=.17f&&vx*old.vx+vy*old.vy>.65f*speed*old_speed) {
        object.vx=.65f*vx+.35f*old.vx;
        object.vy=.65f*vy+.35f*old.vy;
        moving_.push_back(object);
      }
    }
    previous_=std::move(current);
    return moving_;
  }

 private:
  static std::vector<MovingObstacle> clusters(XY robot,const std::vector<XY>& points) {
    constexpr float resolution=.08f;
    constexpr int width=75;
    std::array<bool,width*width> cells{};
    const int ox=std::floor(robot[0]/resolution)-width/2;
    const int oy=std::floor(robot[1]/resolution)-width/2;
    for (const auto& p:points) {
      if (!std::isfinite(p[0]+p[1])) continue;
      const int x=int(std::floor(p[0]/resolution))-ox;
      const int y=int(std::floor(p[1]/resolution))-oy;
      if (x>=0&&x<width&&y>=0&&y<width) cells[y*width+x]=true;
    }
    std::vector<MovingObstacle> objects;
    std::vector<int> connected;
    connected.reserve(256);
    for (int seed=0;seed<width*width;++seed) {
      if (!cells[seed]) continue;
      cells[seed]=false;
      connected.clear();connected.push_back(seed);
      int min_x=width,min_y=width,max_x=0,max_y=0,sum_x=0,sum_y=0;
      for (size_t i=0;i<connected.size();++i) {
        const int x=connected[i]%width,y=connected[i]/width;
        min_x=std::min(min_x,x);min_y=std::min(min_y,y);
        max_x=std::max(max_x,x);max_y=std::max(max_y,y);
        sum_x+=x;sum_y+=y;
        for (int ny=std::max(0,y-1);ny<=std::min(width-1,y+1);++ny) {
          for (int nx=std::max(0,x-1);nx<=std::min(width-1,x+1);++nx) {
            const int cell=ny*width+nx;
            if (cells[cell]) {cells[cell]=false;connected.push_back(cell);}
          }
        }
      }
      if (connected.size()<5||max_x-min_x>11||max_y-min_y>11||
          min_x==0||max_x==width-1||min_y==0||max_y==width-1) continue;
      const float n=connected.size();
      const float diagonal=std::hypot(max_x-min_x+1,max_y-min_y+1);
      const float radius=std::clamp(.5f*resolution*diagonal,.16f,.40f);
      objects.push_back({resolution*(ox+.5f+sum_x/n),resolution*(oy+.5f+sum_y/n),0.f,0.f,radius});
    }
    return objects;
  }

  double last_stamp_=0.;
  std::vector<MovingObstacle> previous_,moving_;
};

inline float movingClearanceCost(float x,float y,float cx,float cy,float clearance_sq) {
  const float dx=x-cx,dy=y-cy;
  const float overlap=std::max(0.f,1.f-(dx*dx+dy*dy)/clearance_sq);
  return overlap*overlap;
}

}  // namespace g1_navigation
