#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <future>
#include <optional>
#include <nlohmann/json.hpp>

#include <angles/angles.h>
#include <behaviortree_cpp_v3/control_node.h>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_msgs/srv/get_costmap.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_util/robot_utils.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include "navigation_recovery_geometry.hpp"

namespace g1_navigation {

inline double steadySeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline std::vector<recovery::Point> recoveryFootprint(const rclcpp::Node::SharedPtr& node) {
  nav2_util::declare_parameter_if_not_declared(node,"recovery_footprint",rclcpp::ParameterValue(std::string{}));
  std::vector<geometry_msgs::msg::Point> parsed;
  if(!nav2_costmap_2d::makeFootprintFromString(node->get_parameter("recovery_footprint").as_string(),parsed)||parsed.size()<3)
    throw std::runtime_error("Invalid recovery footprint");
  std::vector<recovery::Point> out;
  for(const auto& p:parsed) {
    if(!std::isfinite(p.x+p.y))throw std::runtime_error("Nonfinite recovery footprint");
    out.emplace_back(p.x,p.y);
  }
  return out;
}

// Supervise the ordinary planner/controller and ONE native recovery subtree.
// No extra controller, direct velocity publisher or synthetic obstacle removal.
class NavigationSupervisor final : public BT::ControlNode {
 public:
  NavigationSupervisor(const std::string& name,const BT::NodeConfiguration& config)
      :BT::ControlNode(name,config) {
    node_=config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_=config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    body_=recoveryFootprint(node_);
    const auto read=[&](const std::string& key,double fallback) {
      nav2_util::declare_parameter_if_not_declared(node_,key,rclcpp::ParameterValue(fallback));
      return node_->get_parameter(key).as_double();
    };
    tolerance_=read("recovery_goal_tolerance",.10);
    wait_timeout_=read("blocked_wait_timeout",0.);
    if(!std::isfinite(tolerance_+wait_timeout_)||tolerance_<=0||tolerance_>.5||wait_timeout_<0)
      throw std::runtime_error("Invalid navigation waiting/goal parameters");
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor_.add_callback_group(group_,node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;options.callback_group=group_;
    map_sub_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>("/map",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
          const auto& m=*message;
          recovery::Grid grid;grid.width=m.info.width;grid.height=m.info.height;
          grid.resolution=m.info.resolution;grid.x=m.info.origin.position.x;grid.y=m.info.origin.position.y;
          grid.yaw=tf2::getYaw(m.info.origin.orientation);grid.cells.assign(m.data.begin(),m.data.end());
          if(grid.valid() && !m.header.frame_id.empty()) {
            map_=std::move(grid);map_frame_=m.header.frame_id;map_checked_=false;
          }
        },options);
    status_sub_=node_->create_subscription<std_msgs::msg::String>("/g1_cmd_status",rclcpp::QoS(2).reliable(),
        [this](std_msgs::msg::String::ConstSharedPtr message) {
          try {
            const auto value=nlohmann::json::parse(message->data);healthy_=true;sdk_error_=false;
            for(const auto& reason:value.at("blocked")) {
              const std::string r=reason;
              if(r=="odom"||r=="cloud"||r=="marking"||r=="localization"||r=="obstacle_geometry"||
                 r=="obstacle_geometry_stale"||r=="measured_velocity_invalid"||r=="control_processing_timeout")healthy_=false;
              if(r=="collision_stopping_distance")guard_at_=steadySeconds();
            }
            const auto code=value.at("sdk_return_code");sdk_error_=!code.is_null()&&code!=0;
            const auto v=value.at("measured_velocity");
            stopped_=v.is_array()&&v.size()==3&&std::isfinite(v[0].get<double>()+v[1].get<double>()+v[2].get<double>())&&
                std::hypot(v[0].get<double>(),v[1].get<double>())<.03&&std::abs(v[2].get<double>())<.05;
            status_at_=steadySeconds();
          }catch(const std::exception&){healthy_=false;stopped_=false;}
        },options);
    publisher_=node_->create_publisher<std_msgs::msg::String>("/g1_navigation/recovery_status",rclcpp::QoS(1).reliable().transient_local());
  }
  static BT::PortsList providedPorts() {
    return {BT::InputPort<bool>("multiple",false,"NavigateThroughPoses request")};
  }
  BT::NodeStatus tick() override {
    if(childrenCount()!=2)throw BT::LogicError("G1NavigationSupervisor requires navigation and recovery children");
    setStatus(BT::NodeStatus::RUNNING);executor_.spin_some(std::chrono::milliseconds(2));
    const double now=node_->now().seconds(),wall=steadySeconds();
    std::vector<geometry_msgs::msg::PoseStamped> requested;
    bool multiple=false;getInput("multiple",multiple);
    if(multiple)config().blackboard->get("goals",requested);
    else {geometry_msgs::msg::PoseStamped goal;config().blackboard->get("goal",goal);requested.push_back(goal);}
    if(requested.empty())return fail("invalid_goal","目标列表为空");
    if(now<last_time_){history_->clear();last_record_=-1e9;}
    if(!initialized_||requested!=requested_||now<last_time_) {
      haltChildren();requested_=requested;initialized_=true;map_checked_=false;phase_=Phase::Sensors;
      terminal_=false;
      blocked_since_=-1.;attempts_=0;stable_since_=-1.;backtrack_used_=false;
      config().blackboard->set("g1_backtrack_used",false);
      config().blackboard->set("g1_backtrack_allowed",false);
      config().blackboard->set("g1_backtrack_reason",std::string{});
      config().blackboard->set("path",nav_msgs::msg::Path());
      if(multiple)config().blackboard->set("remaining_goals",requested);
    }
    last_time_=now;
    if(!map_.valid())return pause("waiting_map","等待静态地图，未执行移动");
    if(!map_checked_) {
      map_goals_.clear();
      for(const auto& requested_goal:requested_) {
        geometry_msgs::msg::PoseStamped goal;
        if(!nav2_util::transformPoseInTargetFrame(requested_goal,goal,*tf_,map_frame_,.10))
          return pause("waiting_transform","等待目标坐标变换");
        const auto state=recovery::goalState(map_,body_,goal.pose.position.x,goal.pose.position.y,
                                             tf2::getYaw(goal.pose.orientation),tolerance_);
        if(state==recovery::GoalState::Outside)return fail("goal_outside_map","目标位于地图外，请重新指定目标");
        if(state==recovery::GoalState::Unknown)return fail("goal_unknown","目标位于未建图区，无法确认可达，请先补充地图");
        if(state==recovery::GoalState::Occupied)return fail("goal_in_static_obstacle","目标位于静态墙体或障碍内部");
        if(state==recovery::GoalState::FootprintBlocked)return fail("goal_cannot_fit","目标到达容差内没有容纳机器人轮廓的安全站位");
        map_goals_.push_back(goal);
      }
      map_checked_=true;
    }
    if(sdk_error_)return fail("sdk_error","机器人速度接口报错，任务结束，请检查机器人状态");
    // Keep measuring actual odometric travel during a brief cloud outage.
    // recordTravel itself invalidates stale TF, gaps and jumps. Current cloud
    // and localization must still recover before ANY recovery can run.
    recordTravel(now);
    if(!healthy_||wall-status_at_>1.5)return pause("waiting_sensors","定位、雷达或里程计异常；暂停等待恢复，不执行脱困");
    geometry_msgs::msg::PoseStamped current;
    if(nav2_util::getCurrentPose(current,*tf_,"odom","base_footprint",.20)) {
      bool used=false;config().blackboard->get("g1_backtrack_used",used);
      if(used&&!backtrack_used_) {backtrack_anchor_=current;backtrack_used_=true;}
      if(phase_==Phase::Following&&blocked_since_>=0&&
          std::hypot(current.pose.position.x-blocked_pose_.pose.position.x,
                     current.pose.position.y-blocked_pose_.pose.position.y)>.5)blocked_since_=-1.;
      if(backtrack_used_&&phase_==Phase::Following&&
          std::hypot(current.pose.position.x-backtrack_anchor_.pose.position.x,
                     current.pose.position.y-backtrack_anchor_.pose.position.y)>.6) {
        backtrack_used_=false;config().blackboard->set("g1_backtrack_used",false);
      }
    }
    if(phase_==Phase::Sensors) {
      if(stable_since_<0)stable_since_=now;
      announce("waiting_sensors","数据已恢复，确认稳定后继续");
      if(now-stable_since_<.5)return BT::NodeStatus::RUNNING;
      phase_=Phase::Following;
    }
    if(wait_timeout_>0&&blocked_since_>=0&&now-blocked_since_>wait_timeout_)
      return fail("blocked_timeout","堵路等待已达到用户设置的时限");
    if(phase_==Phase::Following) {
      announce("following","规划与跟踪目标");
      const auto result=children_nodes_[0]->executeTick();
      if(result==BT::NodeStatus::SUCCESS){terminal_=true;announce("arrived","本次跟踪完成");return result;}
      if(result==BT::NodeStatus::RUNNING)return result;
      haltChild(0);config().blackboard->set("path",nav_msgs::msg::Path());++attempts_;
      geometry_msgs::msg::PoseStamped start;
      if(nav2_util::getCurrentPose(start,*tf_,map_frame_,"base_footprint",.20)) {
        for(const auto& goal:map_goals_) {
          if(recovery::staticallySeparated(map_,start.pose.position.x,start.pose.position.y,
                                          goal.pose.position.x,goal.pose.position.y))
            return fail("statically_disconnected","静态墙体将目标与当前位置完全隔开，地图中没有连通路线");
          start=goal;
        }
      }
      if(blocked_since_<0){blocked_since_=now;blocked_pose_=current;}
      phase_=Phase::Settling;settle_started_=now;stable_since_=-1.;
    }
    if(phase_==Phase::Settling) {
      announce("waiting_route","本次规划或跟踪未完成，保留目标并准备重试");
      if(stopped_){if(stable_since_<0)stable_since_=now;}else stable_since_=-1.;
      if((stable_since_<0||now-stable_since_<.5)&&now-settle_started_<2.)return BT::NodeStatus::RUNNING;
      config().blackboard->set("g1_backtrack_allowed",stopped_&&!backtrack_used_);
      phase_=Phase::Recovery;recovery_started_=wall;
    }
    if(phase_==Phase::Recovery) {
      // The final gate has already stopped unsafe motion. Do not repeatedly
      // pulse a backup against that stop: cancel this one attempt and wait.
      if(backtrack_used_&&guard_at_>recovery_started_&&children_nodes_[1]->status()==BT::NodeStatus::RUNNING) {
        haltChild(1);config().blackboard->set("g1_backtrack_allowed",false);
        phase_=Phase::Waiting;retry_at_=now+2.;
        announce("waiting_route","后退受到障碍保护，停止本次脱困并继续等待");
        return BT::NodeStatus::RUNNING;
      }
      const auto result=children_nodes_[1]->executeTick();
      bool used=false;config().blackboard->get("g1_backtrack_used",used);
      if(result==BT::NodeStatus::RUNNING) {
        if(used)announce("backtracking","正在执行一次受保护的短距离原路后退");
        return result;
      }
      haltChild(1);config().blackboard->set("g1_backtrack_allowed",false);phase_=Phase::Waiting;retry_at_=now+2.;
    }
    if(phase_==Phase::Waiting) {
      std::string denied;config().blackboard->get("g1_backtrack_reason",denied);
      announce("waiting_route","保留原目标等待通路；约两秒后重试，可取消或换目标"+
          (denied.empty()?std::string{}:"；未后退原因："+denied));
      if(now>=retry_at_){phase_=Phase::Following;announce("retrying","重新尝试原目标");}
    }
    return BT::NodeStatus::RUNNING;
  }
  void halt() override {
    BT::ControlNode::halt();initialized_=false;history_->clear();
    config().blackboard->set("g1_backtrack_allowed",false);
    // Keep the terminal reason latched; an immediate halt must not overwrite
    // "goal inside wall" with a generic "inactive" before tools can read it.
    if(!terminal_)announce("inactive","导航已取消、切换或结束");
  }
 private:
  enum class Phase {Sensors,Following,Settling,Recovery,Waiting};
  BT::NodeStatus fail(const std::string& state,const std::string& reason) {
    terminal_=true;
    haltChildren();config().blackboard->set("g1_backtrack_allowed",false);announce(state,reason,true);
    return BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus pause(const std::string& state,const std::string& reason) {
    if(phase_!=Phase::Sensors)haltChildren();
    phase_=Phase::Sensors;stable_since_=-1.;
    config().blackboard->set("g1_backtrack_allowed",false);announce(state,reason);
    return BT::NodeStatus::RUNNING;
  }
  void announce(const std::string& state,const std::string& reason,bool error=false) {
    const double wall=steadySeconds();
    if(state!=last_state_||reason!=last_reason_) {
      if(error)RCLCPP_ERROR(node_->get_logger(),"%s",reason.c_str());
      else RCLCPP_INFO(node_->get_logger(),"%s",reason.c_str());
    }else if(wall-last_publish_<1.)return;
    last_state_=state;last_reason_=reason;last_publish_=wall;
    std_msgs::msg::String message;
    message.data=nlohmann::json{{"state",state},{"reason",reason},{"attempts",attempts_},
        {"waiting_s",blocked_since_<0?0.:std::max(0.,node_->now().seconds()-blocked_since_)}}.dump();
    publisher_->publish(message);
  }
  void recordTravel(double now) {
    if(now-last_record_<.1)return;
    last_record_=now;
    geometry_msgs::msg::PoseStamped pose;
    if(!nav2_util::getCurrentPose(pose,*tf_,"odom","base_footprint",.20)){history_->clear();return;}
    const double stamp=rclcpp::Time(pose.header.stamp).seconds();
    if(now-stamp<-.2||now-stamp>.2){history_->clear();return;}
    if(!history_->empty()) {
      const auto& old=history_->back();const double gap=stamp-rclcpp::Time(old.header.stamp).seconds();
      if(gap<0||gap>.3||std::hypot(pose.pose.position.x-old.pose.position.x,pose.pose.position.y-old.pose.position.y)>.3)history_->clear();
      else if(gap==0)return;
    }
    history_->push_back(pose);if(history_->size()>220)history_->pop_front();
    config().blackboard->set("g1_recent_travel",history_);
  }
  rclcpp::Node::SharedPtr node_;std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  recovery::Grid map_;std::string map_frame_,last_state_,last_reason_;
  std::vector<recovery::Point> body_;std::vector<geometry_msgs::msg::PoseStamped> requested_,map_goals_;
  std::shared_ptr<std::deque<geometry_msgs::msg::PoseStamped>> history_=std::make_shared<std::deque<geometry_msgs::msg::PoseStamped>>();
  geometry_msgs::msg::PoseStamped blocked_pose_,backtrack_anchor_;
  Phase phase_=Phase::Sensors;bool initialized_=false,map_checked_=false,healthy_=false,stopped_=false,sdk_error_=false,backtrack_used_=false,terminal_=false;
  double tolerance_=.1,wait_timeout_=0.,last_time_=0.,status_at_=-1e9,stable_since_=-1.,blocked_since_=-1.,
      settle_started_=0.,retry_at_=0.,last_publish_=-1e9,last_record_=-1e9,guard_at_=-1e9,recovery_started_=0.;
  unsigned attempts_=0;
};

class CanBacktrack final : public BT::StatefulActionNode {
 public:
  CanBacktrack(const std::string& name,const BT::NodeConfiguration& config)
      : BT::StatefulActionNode(name,config) {
    node_=config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_=config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    nav2_util::declare_parameter_if_not_declared(node_,"enable_backup_recovery",rclcpp::ParameterValue(false));
    body_=recoveryFootprint(node_);
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor_.add_callback_group(group_,node_->get_node_base_interface());
    client_=node_->create_client<nav2_msgs::srv::GetCostmap>("/local_costmap/get_costmap",rmw_qos_profile_services_default,group_);
  }
  static BT::PortsList providedPorts(){return {};}
  BT::NodeStatus onStart() override {
    if(!node_->get_parameter("enable_backup_recovery").as_bool()) return deny("用户关闭了自动后退");
    bool allowed=false,used=false;
    config().blackboard->get("g1_backtrack_allowed",allowed);config().blackboard->get("g1_backtrack_used",used);
    if(!allowed||used)return deny("未站稳或本处已尝试过一次后退");
    if(!client_->service_is_ready())return deny("局部地图查询服务尚未就绪");
    std::shared_ptr<std::deque<geometry_msgs::msg::PoseStamped>> history;
    if(!config().blackboard->get("g1_recent_travel",history) || history->size()<3) return deny("近期有效行走记录不足");
    geometry_msgs::msg::PoseStamped now;
    if(!nav2_util::getCurrentPose(now,*tf_,"odom","base_footprint",.20)) return deny("没有当前里程计位姿");
    const double age=(node_->now()-rclcpp::Time(now.header.stamp)).seconds();
    if(age<-.20||age>.20)return deny("当前里程计位姿过时");
    const double yaw=tf2::getYaw(now.pose.orientation),c=std::cos(yaw),s=std::sin(yaw);
    for(auto it=history->rbegin();it!=history->rend();++it) {
      if((node_->now()-rclcpp::Time(it->header.stamp)).seconds()>20) break;
      const double dx=it->pose.position.x-now.pose.position.x,dy=it->pose.position.y-now.pose.position.y;
      const double behind=-(c*dx+s*dy),cross=-s*dx+c*dy;
      if(std::abs(cross)>.08 || behind<-.08 ||
          std::abs(angles::shortest_angular_distance(yaw,tf2::getYaw(it->pose.orientation)))>.35) return deny("近期行走轨迹不是可原路退出的直路");
      if(behind>=.30) {
        start_=now;requested_at_=steadySeconds();
        future_.emplace(client_->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>()));
        return BT::NodeStatus::RUNNING;
      }
    }
    return deny("近期没有至少30 cm的直路记录");
  }
  BT::NodeStatus onRunning() override {
    executor_.spin_some(std::chrono::milliseconds(2));
    if(future_->wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      if(steadySeconds()-requested_at_<.5)return BT::NodeStatus::RUNNING;
      client_->remove_pending_request(*future_);future_.reset();return deny("局部地图查询超时");
    }
    const auto response=future_->get();future_.reset();const auto& message=response->map;
    const auto& m=message.metadata;
    recovery::Grid grid;grid.width=m.size_x;grid.height=m.size_y;grid.resolution=m.resolution;
    grid.x=m.origin.position.x;grid.y=m.origin.position.y;grid.yaw=tf2::getYaw(m.origin.orientation);
    grid.occupied=254;grid.unknown=255;grid.cells.assign(message.data.begin(),message.data.end());
    const double age=(node_->now()-rclcpp::Time(m.update_time)).seconds();
    if(!grid.valid()||message.header.frame_id!="odom"||age<-.2||age>.4)return deny("局部地图无效、坐标系不符或过时");
    geometry_msgs::msg::PoseStamped now;
    if(!nav2_util::getCurrentPose(now,*tf_,"odom","base_footprint",.20))return deny("查询后里程计位姿不可用");
    const double yaw=tf2::getYaw(now.pose.orientation),c=std::cos(yaw),s=std::sin(yaw);
    if(std::hypot(now.pose.position.x-start_.pose.position.x,now.pose.position.y-start_.pose.position.y)>.03||
        std::abs(angles::shortest_angular_distance(tf2::getYaw(start_.pose.orientation),yaw))>.05)
      return deny("地图查询期间机器人仍在运动");
    const double x=now.pose.position.x,y=now.pose.position.y;
    // Only a near-body obstruction can justify this recovery. A person
    // blocking a distant doorway calls for waiting, not pointless backing up.
    bool near=false;double hx=0,hy=0;
    for(const auto& p:body_){hx=std::max(hx,std::abs(p.first));hy=std::max(hy,std::abs(p.second));}
    for(unsigned gy=0;gy<grid.height;++gy)for(unsigned gx=0;gx<grid.width;++gx) {
      if(grid.cells[gy*grid.width+gx]!=254)continue;
      const double mx=(gx+.5)*grid.resolution,my=(gy+.5)*grid.resolution;
      const double wx=grid.x+std::cos(grid.yaw)*mx-std::sin(grid.yaw)*my-x;
      const double wy=grid.y+std::sin(grid.yaw)*mx+std::cos(grid.yaw)*my-y;
      const double bx=c*wx+s*wy,by=-s*wx+c*wy;
      if(bx>=-.05&&bx<=hx+.25&&std::abs(by)<=hy+.15)near=true;
    }
    if(!near)return deny("障碍未贴近机器人，无需后退");
    for(double distance=0;distance<=.201;distance+=.02) {
      if(!recovery::poseFree(grid,body_,x-distance*c,y-distance*s,yaw))return deny("当前后方或扫掠轮廓不安全");
    }
    config().blackboard->set("g1_backtrack_used",true);
    config().blackboard->set("g1_backtrack_reason",std::string{});
    RCLCPP_WARN(node_->get_logger(),"近障卡住：已核对最近走过的直路与当前后方轮廓，低速后退20 cm后重规划");
    return BT::NodeStatus::SUCCESS;
  }
  void onHalted() override {
    if(future_&&future_->valid())client_->remove_pending_request(*future_);
    future_.reset();
  }
 private:
  BT::NodeStatus deny(const std::string& reason) {
    config().blackboard->set("g1_backtrack_reason",reason);
    if(reason!=last_denial_) {
      RCLCPP_INFO(node_->get_logger(),"本次不后退：%s",reason.c_str());last_denial_=reason;
    }
    return BT::NodeStatus::FAILURE;
  }
  rclcpp::Node::SharedPtr node_;std::shared_ptr<tf2_ros::Buffer> tf_;
  std::vector<recovery::Point> body_;geometry_msgs::msg::PoseStamped start_;
  rclcpp::CallbackGroup::SharedPtr group_;rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr client_;
  std::optional<rclcpp::Client<nav2_msgs::srv::GetCostmap>::FutureAndRequestId> future_;
  double requested_at_=0.;std::string last_denial_;
};
}  // namespace g1_navigation

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<g1_navigation::NavigationSupervisor>("G1NavigationSupervisor");
  factory.registerNodeType<g1_navigation::CanBacktrack>("G1CanBacktrack");
}
