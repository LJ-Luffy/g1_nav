#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <queue>
#include <optional>
#include <string>
#include <limits>
#include <utility>
#include <vector>

namespace g1_navigation::recovery {
inline constexpr double escapeMinDistance=.10,escapePreferredDistance=.25,escapeMaxDistance=.50,escapeMaxTime=8.,escapeMaxSpeed=.15;
// Watch actual closing toward the fixed escape endpoint, not requested speed
// or arbitrary stance motion. The default four seconds covers walking startup
// and stance transfer; final-pose control can reuse its existing longer timeout.
// A reversal alone never resets the progress deadline.
struct EscapeProgress {
  double best=std::numeric_limits<double>::infinity();
  double at=std::numeric_limits<double>::quiet_NaN();
  bool update(double remaining,double now,double duration=4.) {
    if(!std::isfinite(remaining+now)||remaining<0)return false;
    if(!std::isfinite(at)) {best=remaining;at=now;}
    if(now<at)return false;
    if(remaining<=best-.01) {best=remaining;at=now;}
    return now-at<=duration;
  }
};
// Prefer final-pose control nearby. Once the caller confirms repeated failures
// and a full prolonged stall, XY tolerance alone cannot forbid recovery: yaw
// may still be blocked. Success is decided by the complete goal checker.
inline bool translationRecoveryNeeded(double goal_distance,double tolerance,
    bool persistent_near_goal_stall=false) {
  return std::isfinite(goal_distance+tolerance) && (goal_distance > std::max(.15,2*tolerance) ||
      persistent_near_goal_stall);
}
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

struct SensorInterruption {
  double began=std::numeric_limits<double>::quiet_NaN();
  bool retain(bool healthy, bool following, double now) {
    if(healthy||!following){began=std::numeric_limits<double>::quiet_NaN();return false;}
    if(!std::isfinite(began)||now<began)began=now;
    // Only retain the Action, never permission to move: the final gate has
    // already stopped output and keeps its original sensor deadline.
    return now-began<.25;
  }
};

// Use actual odom displacement, not an MPPI exception or the requested
// velocity, as evidence of being stuck. Match the native progress checker:
// 5 cm or 0.15 rad is progress. Wait the full 6 s window unless the static
// map already proves the padded stand is blocked. That start cannot produce
// a valid native rollout, so its first failure can use the checked exit.
struct StuckEvidence {
  double x=0,y=0,yaw=0,at=0;
  unsigned failures=0;
  bool valid=false;
  void observe(double px,double py,double angle,double now) {
    if(!std::isfinite(px+py+angle+now)){valid=false;failures=0;return;}
    const double turn=std::remainder(angle-yaw,2*M_PI);
    if(!valid||now<at||std::hypot(px-x,py-y)>=.05||std::abs(turn)>=.15) {
      x=px;y=py;yaw=angle;at=now;failures=0;valid=true;
    }
  }
  bool needsRecovery(double now,double duration=6.,bool blocked_stand=false) const {
    return valid&&(blocked_stand?failures>=1:(failures>=2&&now-at>=duration));
  }
};

struct Contacts { std::vector<int> cells; double area=0; bool unknown=false; };
inline double pointClearance(const std::vector<Point>& polygon,double x,double y) {
  double distance=std::numeric_limits<double>::infinity();bool inside=false;
  for(size_t i=0;i<polygon.size();++i) {
    const auto [ax,ay]=polygon[i];const auto [bx,by]=polygon[(i+1)%polygon.size()];
    const double dx=bx-ax,dy=by-ay,length=dx*dx+dy*dy;
    if(length<1e-12)continue;
    const double f=std::clamp(((x-ax)*dx+(y-ay)*dy)/length,0.,1.);
    distance=std::min(distance,std::hypot(x-ax-f*dx,y-ay-f*dy));
    if((ay>y)!=(by>y))inside^=x<ax+dx*(y-ay)/dy;
  }
  return inside?-distance:distance;
}
inline double clippedCellArea(std::vector<Point> polygon,int x,int y) {
  for(int edge=0;edge<4;++edge) {
    const bool axis=edge<2;const double bound=axis?x+(edge==1):y+(edge==3);
    const bool lower=edge==0||edge==2;
    std::vector<Point> clipped;
    for(size_t i=0;i<polygon.size();++i) {
      const auto a=polygon[i],b=polygon[(i+1)%polygon.size()];
      const double av=(axis?a.first:a.second)-bound,bv=(axis?b.first:b.second)-bound;
      const bool ai=lower?av>=0:av<=0,bi=lower?bv>=0:bv<=0;
      if(ai)clipped.push_back(a);
      if(ai!=bi) {
        const double f=av/(av-bv);
        clipped.emplace_back(a.first+f*(b.first-a.first),a.second+f*(b.second-a.second));
      }
    }
    polygon=std::move(clipped);if(polygon.empty())return 0;
  }
  double area=0;
  for(size_t i=0;i<polygon.size();++i) {
    const auto a=polygon[i],b=polygon[(i+1)%polygon.size()];area+=a.first*b.second-b.first*a.second;
  }
  return std::abs(area)*.5;
}
inline Contacts contacts(const Grid& grid,const std::vector<Point>& body,double x,double y,double yaw) {
  Contacts out;
  if(!grid.valid()||body.size()<3||!std::isfinite(x+y+yaw)){out.unknown=true;return out;}
  const double c=std::cos(yaw),s=std::sin(yaw);
  std::vector<Point> polygon;double minx=1e30,miny=1e30,maxx=-1e30,maxy=-1e30;
  for(const auto& [bx,by]:body) {
    auto p=grid.local(x+c*bx-s*by,y+s*bx+c*by);polygon.push_back(p);
    minx=std::min(minx,p.first);miny=std::min(miny,p.second);maxx=std::max(maxx,p.first);maxy=std::max(maxy,p.second);
  }
  if(minx<0||miny<0||maxx>=grid.width||maxy>=grid.height){out.unknown=true;return out;}
  for(int iy=int(miny);iy<=int(maxy);++iy)for(int ix=int(minx);ix<=int(maxx);++ix) {
    const int at=iy*grid.width+ix;
    if(!grid.blocked(at)||!overlapsCell(polygon,ix,iy))continue;
    if(grid.cells[at]==grid.unknown)out.unknown=true;
    out.cells.push_back(at);out.area+=clippedCellArea(polygon,ix,iy)*grid.resolution*grid.resolution;
  }
  return out;
}

// Strict grid fit is the default. A raw_candidate permits only decreasing
// overlap with ORIGINAL occupied squares, without entering a new body cell.
// It MUST pass independent raw-point preflight before motion, and continuous
// clearance/braking checks during motion. The full padded endpoint must fit.
// Unknown space is never an escape route. No map cells are modified.
// Only intermediate braking samples of an already checked complete exit may
// omit the clear-endpoint requirement; ordinary escape requests keep it.
inline bool recedingPathFree(const Grid& grid,const std::vector<Point>& body,
    const std::vector<Point>& padded,double x,double y,double yaw,double dx,double dy,double dyaw=0.,
    std::string* failure=nullptr,bool raw_candidate=false,bool require_clear_endpoint=true) {
  const auto deny=[&](const char* why){if(failure)*failure=why;return false;};
  const double length=std::hypot(dx,dy);
  if(!std::isfinite(length+dyaw))return deny("request_bounds");
  const auto initial_body=contacts(grid,body,x,y,yaw);
  const bool start_fits=raw_candidate?!initial_body.unknown:poseFree(grid,body,x,y,yaw);
  if(!start_fits)return deny("body_start");
  const auto initial_padding=contacts(grid,padded,x,y,yaw);
  if(initial_padding.unknown)return deny("start_unknown");
  bool cleared=false;
  const int steps=std::max(1,int(std::ceil(length/std::min(.02,grid.resolution/3))));
  const int turns=std::max(1,int(std::ceil(std::abs(dyaw)/.025)));
  std::vector<double> previous_area(turns+1,initial_padding.area);
  std::vector<double> previous_body_area(turns+1,initial_body.area);
  for(int k=0;k<=steps;++k) {
    const double f=double(k)/steps,px=x+f*dx,py=y+f*dy;
    bool all_clear=true;
    // Cover the entire correction-angle envelope, not just its final pose.
    for(int j=0;j<=turns;++j) {
      const double angle=yaw+dyaw*j/turns;
      if(raw_candidate) {
        const auto hit=contacts(grid,body,px,py,angle);
        if(hit.unknown||hit.area>previous_body_area[j]+1e-9||
            std::any_of(hit.cells.begin(),hit.cells.end(),[&](int at) {
              return !std::binary_search(initial_body.cells.begin(),initial_body.cells.end(),at);
            }))return deny("body_sweep");
        previous_body_area[j]=hit.area;
      }else if(!poseFree(grid,body,px,py,angle))return deny("body_sweep");
      const auto hit=contacts(grid,padded,px,py,angle);
      if(hit.unknown)return deny("unknown_sweep");
      // Recovery must exit the current tight spot. Do not first move deeper
      // toward a chair/person merely because the far endpoint looks clear.
      // With precise preflight, actual per-point clearance/braking determines
      // approach, not the overlap area of an enlarged 5 cm raster square.
      if(!raw_candidate&&hit.area>previous_area[j]+1e-9)return deny("padding_approach");
      previous_area[j]=hit.area;
      all_clear=all_clear&&hit.cells.empty();
    }
    cleared=all_clear;
  }
  return cleared||!require_clear_endpoint ? true : deny("padded_endpoint");
}

inline bool escapePathFree(const Grid& grid,const std::vector<Point>& body,
    const std::vector<Point>& padded,double x,double y,double yaw,double dx,double dy,double dyaw=0.,
    std::string* failure=nullptr,bool raw_candidate=false,bool require_clear_endpoint=true) {
  if(std::hypot(dx,dy)>escapeMaxDistance+.06||std::abs(dyaw)>.16) {
    if(failure)*failure="request_bounds";
    return false;
  }
  return recedingPathFree(grid,body,padded,x,y,yaw,dx,dy,dyaw,failure,raw_candidate,require_clear_endpoint);
}

struct Escape { double dx=0,dy=0,score=-1e30; };
inline unsigned escapeSector(double dx,double dy) {
  int sector=int(std::lround(std::atan2(dy,dx)/(M_PI/4)));
  return unsigned((sector+8)%8);
}
inline bool turnFree(const Grid& grid,const std::vector<Point>& body,
                     double x,double y,double from,double to) {
  const double angle=std::remainder(to-from,2*M_PI);
  const int count=std::max(1,int(std::ceil(std::abs(angle)/.05)));
  for(int i=0;i<=count;++i)
    if(!poseFree(grid,body,x,y,from+angle*i/count))return false;
  return true;
}
// Check the complete fixed-heading connection, including the endpoint.
inline bool translationFree(const Grid& grid,const std::vector<Point>& body,
                            Point from,Point to,double yaw) {
  if(!poseFree(grid,body,from.first,from.second,yaw)||
     !poseFree(grid,body,to.first,to.second,yaw))return false;
  const double dx=to.first-from.first,dy=to.second-from.second;
  const int n=std::max(1,int(std::ceil(std::hypot(dx,dy)/std::min(.025,grid.resolution/2))));
  for(int i=1;i<n;++i)
    if(!poseFree(grid,body,from.first+dx*i/n,from.second+dy*i/n,yaw))return false;
  return true;
}
inline std::vector<Escape> escapeCandidates(const Grid& grid,const std::vector<Point>& body,
    const std::vector<Point>& padded,double x,double y,double yaw,Point goal,
    std::string* reason=nullptr,double goal_yaw=std::numeric_limits<double>::quiet_NaN()) {
  if(reason)reason->clear();
  if(!grid.valid()||contacts(grid,body,x,y,yaw).unknown) {
    if(reason)*reason="unknown_start";
    return {};
  }
  double hx=0,hy=0;
  for(const auto& p:padded){hx=std::max(hx,std::abs(p.first));hy=std::max(hy,std::abs(p.second));}
  const std::vector<Point> nearby{{hx+.25,hy+.25},{hx+.25,-hy-.25},{-hx-.25,-hy-.25},{-hx-.25,hy+.25}};
  if(contacts(grid,nearby,x,y,yaw).cells.empty()) {
    if(reason)*reason="clear_start"; // Distant blockage: wait, not shuffle.
    return {};
  }
  std::vector<Escape> choices;
  for(double distance:{escapeMinDistance,.15,.20,escapePreferredDistance,.30,.40,escapeMaxDistance})for(double angle:{0.,M_PI,M_PI_2,-M_PI_2,M_PI/4,-M_PI/4,3*M_PI/4,-3*M_PI/4}) {
    const double dx=distance*std::cos(yaw+angle),dy=distance*std::sin(yaw+angle);
    if(!escapePathFree(grid,body,padded,x,y,yaw,dx,dy,0.,nullptr,true))continue;
    const double ex=x+dx,ey=y+dy;double clearance=.75;
    const auto [cx,cy]=grid.local(ex,ey);const int radius=int(std::ceil(1./grid.resolution));
    for(int gy=std::max(0,int(cy)-radius);gy<=std::min(int(grid.height)-1,int(cy)+radius);++gy)
      for(int gx=std::max(0,int(cx)-radius);gx<=std::min(int(grid.width)-1,int(cx)+radius);++gx)
        if(grid.blocked(gy*grid.width+gx))
          clearance=std::min(clearance,std::hypot(gx+.5-cx,gy+.5-cy)*grid.resolution);
    const double progress=std::hypot(goal.first-x,goal.second-y)-std::hypot(goal.first-ex,goal.second-ey);
    const double score=2*clearance+.15*progress-.05*distance;
    choices.push_back(Escape{dx,dy,score});
  }
  std::stable_sort(choices.begin(),choices.end(),[](const auto& a,const auto& b){
    const double da=std::abs(std::hypot(a.dx,a.dy)-escapePreferredDistance);
    const double db=std::abs(std::hypot(b.dx,b.dy)-escapePreferredDistance);
    return std::abs(da-db)>.01 ? da<db : a.score>b.score;
  });
  // Prefer room to resume forward tracking, rather than immediately needing
  // another exit. Omni-only candidates remain available when no turn fits.
  std::stable_partition(choices.begin(),choices.end(),[&](const auto& c) {
    return turnFree(grid,padded,x+c.dx,y+c.dy,yaw,
        std::atan2(goal.second-y-c.dy,goal.first-x-c.dx));
  });
  // An exit that can face the goal position may still be unable to
  // enter its stand. Prefer a useful step with a checked final-heading
  // turn AND connection; retain ordinary exits when no direct entry fits.
  if(std::isfinite(goal_yaw))std::stable_partition(choices.begin(),choices.end(),[&](const auto& c) {
    const double ex=x+c.dx,ey=y+c.dy;
    return translationFree(grid,padded,{ex,ey},goal,goal_yaw)&&
        turnFree(grid,padded,ex,ey,yaw,goal_yaw);
  });
  if(choices.empty()&&reason)*reason="no_safe_sweep";
  return choices;
}
inline std::optional<Escape> selectEscape(const Grid& grid,const std::vector<Point>& body,
    const std::vector<Point>& padded,double x,double y,double yaw,Point goal) {
  const auto choices=escapeCandidates(grid,body,padded,x,y,yaw,goal);
  return choices.empty()?std::optional<Escape>{}:choices.front();
}

// 2D A* only checks the inscribed circle, not the full body. Audit the
// transit route with the same padded rectangle as the local controller.
// Ordinary transit must fit while facing along the route. An independently
// fitting sideways pose does not prove the robot can turn into/out of it.
// Local avoidance and recovery retain Omni translation.
// Only the first 20 cm and final 50 cm remain under local pose adjustment.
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
      if(std::hypot(x-path.front().first,y-path.front().second)<.20||
         std::hypot(x-path.back().first,y-path.back().second)<.50)continue;
      if(!poseFree(grid,body,x,y,yaw)&&
          (blocked.empty()||std::hypot(x-blocked.back().first,y-blocked.back().second)>.12))
        blocked.emplace_back(x,y);
    }
  }
  return blocked;
}

// Move the middle of a narrow, two-sided passage toward equal clearance.
// Use metre-based windows so the result is independent of waypoint spacing.
inline std::vector<Point> centeredTransit(const Grid& grid,const std::vector<Point>& path) {
  if (path.size()<3) return path;
  std::vector<double> arc(path.size());
  for (size_t i=1;i<path.size();++i)
    arc[i]=arc[i-1]+std::hypot(path[i].first-path[i-1].first,path[i].second-path[i-1].second);
  const double step=std::min(grid.resolution/2,.025);
  std::vector<Point> offsets(path.size(),{0.,0.});
  for (size_t i=1;i+1<path.size();++i) {
    if (arc[i]<.25||arc.back()-arc[i]<.55) continue;
    const auto before=std::lower_bound(arc.begin(),arc.end(),arc[i]-.23)-arc.begin();
    const auto after=std::min(path.size()-1,size_t(std::lower_bound(arc.begin(),arc.end(),arc[i]+.23)-arc.begin()));
    const double x=path[i].first,y=path[i].second;
    const double dx=path[after].first-path[before].first,dy=path[after].second-path[before].second;
    const double length=std::hypot(dx,dy);
    if (length<.10) continue;
    const Point normal{-dy/length,dx/length};
    const auto side=[&](double sign) {
      for (double d=step;d<=.85;d+=step) {
        const int k=grid.index(x+sign*d*normal.first,y+sign*d*normal.second);
        if (k<0||grid.cells[k]==grid.unknown) break;
        if (grid.blocked(k)) return d;
      }
      return 0.;
    };
    const double left=side(1.),right=side(-1.);
    if (left==0.||right==0.) continue;
    const double scale=std::clamp((1.35-left-right)/.25,0.,1.);
    const double shift=scale*std::clamp(.5*(left-right),-.22,.22);
    offsets[i]={normal.first*shift,normal.second*shift};
  }
  auto route=path;
  for (size_t i=1;i+1<path.size();++i) {
    const double fade=std::clamp(std::min((arc[i]-.22)/.36,(arc.back()-arc[i]-.5)/.36),0.,1.);
    if (fade==0.) continue;
    Point shift{0.,0.};double weight=0.;
    for (auto it=std::lower_bound(arc.begin(),arc.end(),arc[i]-.32);
         it!=arc.end()&&*it<arc[i]+.32;++it) {
      const double w=1.-std::abs(*it-arc[i])/.32;
      const auto& p=offsets[it-arc.begin()];
      shift.first+=w*p.first;shift.second+=w*p.second;weight+=w;
    }
    route[i].first+=fade*shift.first/weight;route[i].second+=fade*shift.second/weight;
  }
  return route;
}

enum class GoalState {Valid, Outside, Unknown, Occupied, FootprintBlocked};
// A route may begin with translation at the current body heading. Find the
// shortest such segment which leaves enough room for its next turn.
inline Point departureStand(const Grid& grid,const std::vector<Point>& body,
    const std::vector<Point>& padded,double x,double y,double yaw,double route_yaw) {
  if(turnFree(grid,padded,x,y,yaw,route_yaw))return {x,y};
  if(!poseFree(grid,body,x,y,yaw))return {x,y};
  const bool clear_margin=poseFree(grid,padded,x,y,yaw);
  const double step=std::min(.025,grid.resolution/2);
  for(double distance=step;distance<=escapeMaxDistance+1e-9;distance+=step) {
    for(int direction:{0,8,4,12,2,6,10,14,1,3,5,7,9,11,13,15}) {
      const double angle=yaw+direction*M_PI/8;
      const double dx=distance*std::cos(angle),dy=distance*std::sin(angle);
      if(!turnFree(grid,padded,x+dx,y+dy,yaw,route_yaw))continue;
      const bool free=clear_margin?translationFree(grid,padded,{x,y},{x+dx,y+dy},yaw):
          escapePathFree(grid,body,padded,x,y,yaw,dx,dy);
      if(free)return {x+dx,y+dy};
    }
  }
  return {x,y};
}
inline Point departureStand(const Grid& grid,const std::vector<Point>& body,
                            double x,double y,double yaw,double route_yaw) {
  return departureStand(grid,body,body,x,y,yaw,route_yaw);
}
inline std::optional<Point> goalStand(const Grid& grid, const std::vector<Point>& body,
    double x,double y,double yaw,double tolerance,double turn_from) {
  if(turnFree(grid,body,x,y,turn_from,yaw))return Point{x,y};
  const double step=std::min(.005,grid.resolution/5);
  const int n=int(std::ceil(tolerance/step));
  double best=tolerance*tolerance+1e-12;
  std::optional<Point> stand;
  for(int iy=-n;iy<=n;++iy)for(int ix=-n;ix<=n;++ix) {
    const double dx=ix*step,dy=iy*step,distance=dx*dx+dy*dy;
    if(distance<=tolerance*tolerance+1e-12 && distance<best &&
        turnFree(grid,body,x+dx,y+dy,turn_from,yaw)) {stand=Point{x+dx,y+dy};best=distance;}
  }
  return stand;
}
inline std::optional<Point> goalStand(const Grid& grid,const std::vector<Point>& body,
    double x,double y,double yaw,double tolerance) {
  return goalStand(grid,body,x,y,yaw,tolerance,yaw);
}
inline GoalState goalState(const Grid& grid, const std::vector<Point>& body,
                          double x, double y, double yaw, double tolerance) {
  const int index=grid.index(x,y);
  if(index<0)return GoalState::Outside;
  if(grid.cells[index]==grid.unknown)return GoalState::Unknown;
  if(grid.blocked(index))return GoalState::Occupied;
  // Arrival tolerance is part of the actual contract. Do not reject a pose
  // beside a bench if a safe stand WITHIN that tolerance is available.
  // This is a one-time target check, not trajectory sampling. A half-cell
  // lattice can miss the small valid region within a 5 cm arrival circle.
  return goalStand(grid,body,x,y,yaw,tolerance)?GoalState::Valid:GoalState::FootprintBlocked;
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
