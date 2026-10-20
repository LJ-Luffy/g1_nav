#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <queue>
#include <utility>
#include <vector>

namespace g1_navigation::recovery {
using Point = std::pair<double, double>;

// Raw STATIC occupancy or live local costs, never an inflated static map.
struct Grid {
  unsigned width=0, height=0;
  double resolution=0, x=0, y=0, yaw=0;
  int occupied=65, unknown=-1;
  std::vector<int> cells;

  bool valid() const {
    return width && height && size_t(width)*height<=4000000 &&
        cells.size()==size_t(width)*height && std::isfinite(resolution+x+y+yaw) && resolution>0;
  }
  Point local(double wx, double wy) const {
    const double c=std::cos(yaw),s=std::sin(yaw),dx=wx-x,dy=wy-y;
    return {(c*dx+s*dy)/resolution,(-s*dx+c*dy)/resolution};
  }
  int index(double wx, double wy) const {
    const auto [gx,gy]=local(wx,wy);
    if(!std::isfinite(gx+gy)||gx<0||gy<0||gx>=width||gy>=height)return -1;
    return int(gy)*width+int(gx);
  }
  bool blocked(int index, bool allow_unknown=false) const {
    return index<0 || size_t(index)>=cells.size() ||
        (cells[index]==unknown ? !allow_unknown : cells[index]>=occupied);
  }
};

// Convex polygon versus a complete cell square. Checking only cell centres or
// polygon edges can miss thin occupied cells at the boundary or in the body.
inline bool overlapsCell(const std::vector<Point>& polygon, int x, int y) {
  std::vector<Point> axes{{1,0},{0,1}};
  for(size_t i=0;i<polygon.size();++i) {
    const auto& a=polygon[i];const auto& b=polygon[(i+1)%polygon.size()];
    axes.emplace_back(a.second-b.second,b.first-a.first);
  }
  for(const auto& [ax,ay]:axes) {
    if(std::abs(ax)+std::abs(ay)<1e-12)continue;
    double low=1e30,high=-1e30;
    for(const auto& [px,py]:polygon) {const double v=px*ax+py*ay;low=std::min(low,v);high=std::max(high,v);}
    const double center=(x+.5)*ax+(y+.5)*ay,half=.5*(std::abs(ax)+std::abs(ay));
    if(high<center-half-1e-9||low>center+half+1e-9)return false;
  }
  return true;
}

inline bool poseFree(const Grid& grid, const std::vector<Point>& body, double x, double y, double yaw) {
  if(!grid.valid()||body.size()<3||!std::isfinite(x+y+yaw))return false;
  const double c=std::cos(yaw),s=std::sin(yaw);
  std::vector<Point> polygon;
  double minx=1e30,miny=1e30,maxx=-1e30,maxy=-1e30;
  for(const auto& [bx,by]:body) {
    const auto p=grid.local(x+c*bx-s*by,y+s*bx+c*by);polygon.push_back(p);
    minx=std::min(minx,p.first);miny=std::min(miny,p.second);
    maxx=std::max(maxx,p.first);maxy=std::max(maxy,p.second);
  }
  if(minx<0||miny<0||maxx>=grid.width||maxy>=grid.height)return false;
  for(int gy=int(miny);gy<=int(maxy);++gy)for(int gx=int(minx);gx<=int(maxx);++gx) {
    if(grid.blocked(gy*grid.width+gx) && overlapsCell(polygon,gx,gy))return false;
  }
  return true;
}

// 2D A* only checks the inscribed circle, not the full body. Audit the
// ordinary forward-facing TRANSIT route with the same padded rectangle as
// the local controller. Departure and the final 50 cm remain under the live
// local controller, which can rotate/translate into the requested final pose.
// Sample between path vertices too; a sparse route must not jump over a cell.
inline std::vector<Point> blockedTransit(const Grid& grid, const std::vector<Point>& body,
                                        const std::vector<Point>& path) {
  std::vector<Point> blocked;
  if(path.size()<2)return blocked;
  const double step=std::min(.025,grid.resolution/2);
  for(size_t i=1;i<path.size();++i) {
    const auto [ax,ay]=path[i-1];const auto [bx,by]=path[i];
    const double length=std::hypot(bx-ax,by-ay);
    if(length<1e-9)continue;
    const double yaw=std::atan2(by-ay,bx-ax);
    const int steps=std::max(1,int(std::ceil(length/step)));
    for(int k=0;k<=steps;++k) {
      const double f=double(k)/steps,x=ax+f*(bx-ax),y=ay+f*(by-ay);
      if(std::hypot(x-path.front().first,y-path.front().second)<.50||
         std::hypot(x-path.back().first,y-path.back().second)<.50)continue;
      if(!poseFree(grid,body,x,y,yaw)&&
          (blocked.empty()||std::hypot(x-blocked.back().first,y-blocked.back().second)>.12))
        blocked.emplace_back(x,y);
    }
  }
  return blocked;
}

enum class GoalState {Valid, Outside, Unknown, Occupied, FootprintBlocked};
inline GoalState goalState(const Grid& grid, const std::vector<Point>& body,
                          double x, double y, double yaw, double tolerance) {
  const int index=grid.index(x,y);
  if(index<0)return GoalState::Outside;
  if(grid.cells[index]==grid.unknown)return GoalState::Unknown;
  if(grid.blocked(index))return GoalState::Occupied;
  if(poseFree(grid,body,x,y,yaw))return GoalState::Valid;
  // Arrival tolerance is part of the actual contract. Do not reject a pose
  // beside a bench if a safe stand WITHIN that tolerance is available.
  const double step=std::min(.025,grid.resolution/2);
  const int n=int(std::ceil(tolerance/step));
  for(int iy=-n;iy<=n;++iy)for(int ix=-n;ix<=n;++ix) {
    const double dx=ix*step,dy=iy*step;
    if(std::hypot(dx,dy)<=tolerance+1e-9 && poseFree(grid,body,x+dx,y+dy,yaw))return GoalState::Valid;
  }
  return GoalState::FootprintBlocked;
}

// A necessary (optimistic) condition only: unknown cells are traversable here,
// so missing mapping cannot be mistaken for a proven permanent wall. Live
// people/cost inflation are never used to prove permanent disconnection.
inline bool staticallySeparated(const Grid& grid, double sx, double sy, double gx, double gy) {
  const int start=grid.index(sx,sy),goal=grid.index(gx,gy);
  if(grid.blocked(start,true)||grid.blocked(goal,true))return false;
  std::vector<bool> seen(grid.cells.size());std::queue<int> pending;
  seen[start]=true;pending.push(start);
  while(!pending.empty()) {
    const int at=pending.front();pending.pop();if(at==goal)return false;
    const int x=at%grid.width,y=at/grid.width;
    for(const auto& delta: {std::pair<int,int>{1,0},{-1,0},{0,1},{0,-1}}) {
      const int xx=x+delta.first,yy=y+delta.second;
      if(xx<0||yy<0||xx>=int(grid.width)||yy>=int(grid.height))continue;
      const int next=yy*grid.width+xx;
      if(!seen[next]&&!grid.blocked(next,true)){seen[next]=true;pending.push(next);}
    }
  }
  return true;
}
}  // namespace g1_navigation::recovery
