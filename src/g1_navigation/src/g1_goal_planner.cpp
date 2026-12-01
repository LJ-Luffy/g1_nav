#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "navigation_recovery_geometry.hpp"

namespace g1_navigation {
// Native Smac2D/NavFn still chooses the route. Before sending it to MPPI,
// check the padded rectangular body, not only the smaller inscribed circle.
// A failed transit reference is excluded ONLY for this search: no live
// obstacle layer, static map, goal or velocity command is modified.
class G1RoutePlanner final : public nav2_core::GlobalPlanner {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    auto node=parent.lock();map_=map;clock_=node->get_clock();logger_=node->get_logger();
    nav2_util::declare_parameter_if_not_declared(node,name+".primary_planner",
        rclcpp::ParameterValue(std::string("nav2_smac_planner/SmacPlanner2D")));
    const auto type=node->get_parameter(name+".primary_planner").as_string();
    if(type!="nav2_smac_planner/SmacPlanner2D"&&type!="nav2_navfn_planner/NavfnPlanner")
      throw std::runtime_error("Unsupported G1 route search");
    // This is the actual local planner footprint, including planning padding.
    body_.clear();
    for(const auto& p:map_->getRobotFootprint())body_.emplace_back(p.x,p.y);
    if(body_.size()<3)throw std::runtime_error("G1 route footprint is missing");
    nav2_util::declare_parameter_if_not_declared(node,"escape_body_footprint",rclcpp::ParameterValue(std::string{}));
    std::vector<geometry_msgs::msg::Point> physical;
    const auto footprint=node->get_parameter("escape_body_footprint").as_string();
    if(footprint.empty())physical=map_->getRobotFootprint();
    else if(!nav2_costmap_2d::makeFootprintFromString(footprint,physical))
      throw std::runtime_error("Invalid shared body footprint");
    physical_.clear();
    for(const auto& p:physical)physical_.emplace_back(p.x,p.y);
    loader_=std::make_unique<pluginlib::ClassLoader<nav2_core::GlobalPlanner>>("nav2_core","nav2_core::GlobalPlanner");
    primary_=loader_->createUniqueInstance(type);primary_->configure(parent,name,tf,map);
    RCLCPP_INFO(logger_,"G1 rectangular transit check with native %s; at most four detour searches",type.c_str());
  }
  void activate() override {primary_->activate();}
  void deactivate() override {primary_->deactivate();}
  void cleanup() override {primary_->cleanup();primary_.reset();loader_.reset();}

  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
      const geometry_msgs::msg::PoseStamped& goal) override {
    auto* map=map_->getCostmap();
    // Upstream also holds this recursive map mutex during search. Restore
    // every temporary cell BEFORE releasing it, even if search throws. Thus
    // costmap publishers/updates never see our search exclusions.
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    Restore restore{map,{}};
    recovery::Grid grid;grid.width=map->getSizeInCellsX();grid.height=map->getSizeInCellsY();
    grid.resolution=map->getResolution();grid.x=map->getOriginX();grid.y=map->getOriginY();
    grid.occupied=254;grid.unknown=255;
    grid.cells.assign(map->getCharMap(),map->getCharMap()+size_t(grid.width)*grid.height);
    nav_msgs::msg::Path empty;empty.header=goal.header;
    if(!grid.valid())return empty;
    auto search_start=start;
    std::vector<geometry_msgs::msg::PoseStamped> prefix;
    // Include the checked translation out of a planning-margin overlap
    // before A* starts. Preview and navigation then use the same route.
    const double start_yaw=tf2::getYaw(start.pose.orientation);
    if(!recovery::poseFree(grid,body_,start.pose.position.x,start.pose.position.y,start_yaw)) {
      const auto stand=recovery::departureStand(grid,physical_,body_,start.pose.position.x,
          start.pose.position.y,start_yaw,std::atan2(goal.pose.position.y-start.pose.position.y,
                                                   goal.pose.position.x-start.pose.position.x));
      const double dx=stand.first-start.pose.position.x,dy=stand.second-start.pose.position.y;
      const double distance=std::hypot(dx,dy);
      if(distance>1e-6) {
        search_start.pose.position.x=stand.first;search_start.pose.position.y=stand.second;
        for(int i=0,n=int(std::ceil(distance/.025));i<n;++i) {
          auto pose=start;pose.pose.position.x+=dx*i/n;pose.pose.position.y+=dy*i/n;
          prefix.push_back(pose);
        }
        RCLCPP_INFO_THROTTLE(logger_,*clock_,2000,
            "Route starts with %.1f cm translation out of the planning margin",100*distance);
      }
    }
    const auto began=std::chrono::steady_clock::now();
    for(unsigned attempt=0;attempt<5;++attempt) {
      auto plan=primary_->createPlan(search_start,goal);
      if(plan.poses.empty()) {
        RCLCPP_WARN_THROTTLE(logger_,*clock_,2000,
            "Native route search failed on attempt %u (%s)",attempt,
            attempt?"temporary rectangular detour exclusions":"unchanged live map");
        return plan;
      }
      std::vector<geometry_msgs::msg::PoseStamped> departure;
      size_t ahead=0;double preview=0;
      while(ahead+1<plan.poses.size()&&preview<.4) {
        const auto& a=plan.poses[ahead].pose.position;
        const auto& b=plan.poses[++ahead].pose.position;
        preview+=std::hypot(b.x-a.x,b.y-a.y);
      }
      if(preview>.1) {
        const auto& p=plan.poses[ahead].pose.position;
        const double yaw=tf2::getYaw(search_start.pose.orientation);
        const auto stand=recovery::departureStand(grid,body_,search_start.pose.position.x,search_start.pose.position.y,
            yaw,std::atan2(p.y-search_start.pose.position.y,p.x-search_start.pose.position.x));
        const double distance=std::hypot(stand.first-search_start.pose.position.x,stand.second-search_start.pose.position.y);
        if(distance>1e-6) {
          auto anchor=search_start;anchor.pose.position.x=stand.first;anchor.pose.position.y=stand.second;
          auto route=primary_->createPlan(anchor,goal);
          if(!route.poses.empty()) {
            for(int i=0,n=int(std::ceil(distance/.025));i<=n;++i) {
              auto pose=search_start;pose.header=plan.header;
              pose.pose.position.x+=(stand.first-search_start.pose.position.x)*i/n;
              pose.pose.position.y+=(stand.second-search_start.pose.position.y)*i/n;
              departure.push_back(pose);
            }
            plan=std::move(route);
            RCLCPP_INFO_THROTTLE(logger_,*clock_,2000,
                "Route departure: translate %.1f cm at the measured body heading before turning",100*distance);
          }
        }
      }
      // Grid search returns cell centres, not necessarily the Action goal.
      // Correct only a short, free connection; never bridge an occupied cell
      // or turn a tolerance fallback on the far side of a wall into success.
      const auto& end=plan.poses.back().pose.position;
      const double gap=std::hypot(end.x-goal.pose.position.x,end.y-goal.pose.position.y);
      if(gap>std::max(.10,2*grid.resolution))return empty;
      for(int i=0,n=std::max(1,int(std::ceil(gap/(grid.resolution/4))));i<=n;++i) {
        const double f=double(i)/n;
        if(grid.blocked(grid.index(end.x+f*(goal.pose.position.x-end.x),
                                  end.y+f*(goal.pose.position.y-end.y))))return empty;
      }
      if(gap>1e-6)plan.poses.push_back(goal);
      else plan.poses.back()=goal;
      // Keep the exact requested orientation even for the same-cell branch.
      plan.poses.back().header.frame_id=plan.header.frame_id;
      // The target is fixed in map. It is not a historical odom target at
      // the time the user clicked RViz; use the current TF correction.
      plan.poses.back().header.stamp=builtin_interfaces::msg::Time();
      std::vector<recovery::Point> points;points.reserve(plan.poses.size());
      for(const auto& p:plan.poses)points.emplace_back(p.pose.position.x,p.pose.position.y);
      const auto centered=recovery::centeredTransit(grid,points);
      const bool centered_fits=centered!=points&&recovery::blockedTransit(grid,body_,centered).empty();
      const auto blocked=centered_fits?std::vector<recovery::Point>{}:recovery::blockedTransit(grid,body_,points);
      if(blocked.empty()) {
        if(centered_fits) {
          for(size_t i=1;i+1<plan.poses.size();++i) {
            auto& p=plan.poses[i].pose;
            p.position.x=centered[i].first;p.position.y=centered[i].second;
            const double yaw=std::atan2(centered[i+1].second-centered[i-1].second,
                                        centered[i+1].first-centered[i-1].first);
            p.orientation=tf2::toMsg(tf2::Quaternion(0.,0.,std::sin(yaw/2),std::cos(yaw/2)));
          }
        }
        plan.poses.insert(plan.poses.begin(),departure.begin(),departure.end());
        for(auto& pose:prefix)pose.header=plan.header;
        plan.poses.insert(plan.poses.begin(),prefix.begin(),prefix.end());
        if(attempt)RCLCPP_INFO_THROTTLE(logger_,*clock_,2000,
            "Rectangular transit rejected a narrow shortcut; found detour after %u searches",attempt);
        return plan;
      }
      RCLCPP_WARN_THROTTLE(logger_,*clock_,2000,
          "Rectangular transit blocked: attempt=%u, samples=%zu, first=(%.3f,%.3f), start=(%.3f,%.3f), goal=(%.3f,%.3f), resolution=%.3f",
          attempt,blocked.size(),blocked.front().first,blocked.front().second,
          start.pose.position.x,start.pose.position.y,goal.pose.position.x,goal.pose.position.y,grid.resolution);
      if(attempt==4||std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()>.5)break;
      bool changed=false;
      for(const auto& p:blocked) {
        const auto [gx,gy]=grid.local(p.first,p.second);
        const int reach=int(std::ceil(.20/grid.resolution));
        for(int y=std::max(0,int(gy)-reach);y<=std::min(int(grid.height)-1,int(gy)+reach);++y)
          for(int x=std::max(0,int(gx)-reach);x<=std::min(int(grid.width)-1,int(gx)+reach);++x) {
            const double wx=grid.x+(x+.5)*grid.resolution,wy=grid.y+(y+.5)*grid.resolution;
            if(std::hypot(wx-p.first,wy-p.second)>.20||
               // Protect the start cell and immediate neighbours, not a 40 cm
               // disk which prevented rejecting an unusable departure route.
               std::hypot(wx-start.pose.position.x,wy-start.pose.position.y)<1.5*grid.resolution||
               std::hypot(wx-search_start.pose.position.x,wy-search_start.pose.position.y)<1.5*grid.resolution||
               std::hypot(wx-goal.pose.position.x,wy-goal.pose.position.y)<.40)continue;
            const unsigned index=unsigned(y)*grid.width+unsigned(x);
            if(map->getCost(x,y)>=253)continue;
            restore.cells.emplace_back(index,map->getCost(x,y));map->setCost(x,y,254);changed=true;
          }
      }
      if(!changed)break;
    }
    // Never send the known untrackable shortcut back as a successful route.
    // Waiting/retry stays in the existing BT; there is no independent recovery
    // controller here and no persistent 'fake obstacle' to clear afterwards.
    RCLCPP_WARN_THROTTLE(logger_,*clock_,2000,"No checked rectangular transit route yet; retaining original goal for retry");
    return empty;
  }
 private:
  struct Restore {
    nav2_costmap_2d::Costmap2D* map;
    std::vector<std::pair<unsigned,unsigned char>> cells;
    ~Restore(){for(auto it=cells.rbegin();it!=cells.rend();++it)map->getCharMap()[it->first]=it->second;}
  };
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("g1_route_planner")};
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::GlobalPlanner>> loader_;
  pluginlib::UniquePtr<nav2_core::GlobalPlanner> primary_;
  std::vector<recovery::Point> body_;
  std::vector<recovery::Point> physical_;
};
}
PLUGINLIB_EXPORT_CLASS(g1_navigation::G1RoutePlanner,nav2_core::GlobalPlanner)
