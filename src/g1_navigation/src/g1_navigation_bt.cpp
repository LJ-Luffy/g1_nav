#include <algorithm>
#include <chrono>
#include <cmath>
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
#include <nav_msgs/srv/get_plan.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_msgs/srv/get_costmap.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_behavior_tree/bt_action_node.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_util/robot_utils.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include "navigation_recovery_geometry.hpp"

namespace g1_navigation {

inline double steadySeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline std::vector<recovery::Point> recoveryFootprint(const rclcpp::Node::SharedPtr& node, const std::string& key="recovery_footprint") {
  nav2_util::declare_parameter_if_not_declared(node,key,rclcpp::ParameterValue(std::string{}));
  std::vector<geometry_msgs::msg::Point> parsed;
  if(!nav2_costmap_2d::makeFootprintFromString(node->get_parameter(key).as_string(),parsed)||parsed.size()<3)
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
    progress_timeout_=read("recovery_progress_timeout",6.);
    if(!std::isfinite(tolerance_+wait_timeout_)||tolerance_<=0||tolerance_>.5||wait_timeout_<0)
      throw std::runtime_error("Invalid navigation waiting/goal parameters");
    if(!std::isfinite(progress_timeout_)||progress_timeout_<=0)
      throw std::runtime_error("Invalid recovery progress timeout");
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
    if(!initialized_||requested!=requested_||now<last_time_) {
      haltChildren();requested_=requested;initialized_=true;map_checked_=false;phase_=Phase::Sensors;
      terminal_=false;interruption_={};
      blocked_since_=-1.;attempts_=0;stable_since_=-1.;escape_used_=false;
      stuck_={};
      config().blackboard->set("g1_escape_used",false);
      config().blackboard->set("g1_escape_tried",unsigned(0));
      config().blackboard->set("g1_escape_allowed",false);
      config().blackboard->set("g1_escape_reason",std::string{});
      config().blackboard->set("g1_escape_intent",std::string{});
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
    const bool current_status=wall-status_at_<=1.5;
    if(!healthy_||!current_status) {
      if(interruption_.retain(false,phase_==Phase::Following||phase_==Phase::Recovery,wall)) {
        bool used=false;config().blackboard->get("g1_escape_used",used);
        // Keep the SAME bounded intent while the final gate stops for a brief
        // data/compute gap. Replacing it with waiting_sensors would revoke it
        // and make the next healthy tick reject an otherwise valid exit.
        announce(phase_==Phase::Recovery&&used?"escaping":"waiting_sensors",
                 "出口已停车；短时等待新数据，保留当前动作");
        return BT::NodeStatus::RUNNING;
      }
      return pause("waiting_sensors","定位、雷达或里程计异常；暂停等待恢复，不执行脱困");
    }
    interruption_.retain(true,false,wall);
    geometry_msgs::msg::PoseStamped current;
    const bool current_pose=nav2_util::getCurrentPose(current,*tf_,"odom","base_footprint",.20);
    if(current_pose) {
      if(phase_==Phase::Following)stuck_.observe(current.pose.position.x,current.pose.position.y,
                                               tf2::getYaw(current.pose.orientation),now);
      bool used=false;config().blackboard->get("g1_escape_used",used);
      if(used&&!escape_used_) {escape_anchor_=current;escape_used_=true;}
      // Recovery displacement is not successful path-following progress.
      // Restart this anchor while waiting/recovering, so repeated escapes
      // cannot reset their own direction budget and wander indefinitely.
      if(escape_used_&&phase_!=Phase::Following)escape_anchor_=current;
      if(phase_==Phase::Following&&blocked_since_>=0&&
          std::hypot(current.pose.position.x-blocked_pose_.pose.position.x,
                     current.pose.position.y-blocked_pose_.pose.position.y)>.5)blocked_since_=-1.;
      if(escape_used_&&phase_==Phase::Following&&
          std::hypot(current.pose.position.x-escape_anchor_.pose.position.x,
                     current.pose.position.y-escape_anchor_.pose.position.y)>.6) {
        escape_used_=false;config().blackboard->set("g1_escape_used",false);
        config().blackboard->set("g1_escape_tried",unsigned(0));
      }
    }
    if(phase_==Phase::Sensors) {
      stuck_={};
      // Health/freshness has already passed above; do not add a fixed delay
      // to every new target. The downstream velocity gate remains unchanged.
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
      ++stuck_.failures;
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
      geometry_msgs::msg::PoseStamped current_map;
      const bool have_goal_pose=!map_goals_.empty()&&nav2_util::getCurrentPose(
          current_map,*tf_,map_frame_,"base_footprint",.20);
      const bool near_goal=have_goal_pose&&!recovery::translationRecoveryNeeded(
          std::hypot(current_map.pose.position.x-map_goals_.back().pose.position.x,
                     current_map.pose.position.y-map_goals_.back().pose.position.y),tolerance_,
          stuck_.failures>=3&&stuck_.persistent(now,2*progress_timeout_));
      if(!current_pose||!have_goal_pose||near_goal||!stopped_||!stuck_.persistent(now,progress_timeout_)) {
        config().blackboard->set("g1_escape_allowed",false);
        phase_=Phase::Waiting;retry_at_=now+1.;
        announce("waiting_route",near_goal?"目标附近优先调整位姿；尚无持续失败和无进展的证据，不启动脱困":
            "先重规划原目标；尚无持续卡住证据，不启动脱困");
        return BT::NodeStatus::RUNNING;
      }
      config().blackboard->set("g1_escape_allowed",true);
      phase_=Phase::Recovery;recovery_started_=wall;
    }
    if(phase_==Phase::Recovery) {
      // The final gate has already stopped unsafe motion. Do not repeatedly
      // pulse a backup against that stop: cancel this one attempt and wait.
      if(escape_used_&&guard_at_>recovery_started_&&children_nodes_[1]->status()==BT::NodeStatus::RUNNING) {
        haltChild(1);config().blackboard->set("g1_escape_allowed",false);
        phase_=Phase::Waiting;retry_at_=now+2.;
        announce("waiting_route","脱困受到障碍保护，停止本次尝试并继续等待");
        return BT::NodeStatus::RUNNING;
      }
      const auto result=children_nodes_[1]->executeTick();
      bool used=false;config().blackboard->get("g1_escape_used",used);
      if(result==BT::NodeStatus::RUNNING) {
        if(used)announce("escaping","正在执行一次受保护的短距离脱困");
        return result;
      }
      bool commanded=false;config().blackboard->get("g1_escape_commanded",commanded);
      if(result==BT::NodeStatus::FAILURE&&used&&!commanded&&guard_at_<=recovery_started_) {
        escape_used_=false;config().blackboard->set("g1_escape_used",false);
      }
      haltChild(1);config().blackboard->set("g1_escape_allowed",false);phase_=Phase::Waiting;retry_at_=now+2.;
    }
    if(phase_==Phase::Waiting) {
      std::string denied;config().blackboard->get("g1_escape_reason",denied);
      announce("waiting_route","保留原目标等待通路；约两秒后重试，可取消或换目标"+
          (denied.empty()?std::string{}:"；未脱困原因："+denied));
      if(now>=retry_at_){phase_=Phase::Following;announce("retrying","重新尝试原目标");}
    }
    return BT::NodeStatus::RUNNING;
  }
  void halt() override {
    BT::ControlNode::halt();initialized_=false;interruption_={};
    config().blackboard->set("g1_escape_allowed",false);
    // Keep the terminal reason latched; an immediate halt must not overwrite
    // "goal inside wall" with a generic "inactive" before tools can read it.
    if(!terminal_)announce("inactive","导航已取消、切换或结束");
  }
 private:
  enum class Phase {Sensors,Following,Settling,Recovery,Waiting};
  BT::NodeStatus fail(const std::string& state,const std::string& reason) {
    terminal_=true;
    haltChildren();config().blackboard->set("g1_escape_allowed",false);announce(state,reason,true);
    return BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus pause(const std::string& state,const std::string& reason) {
    bool commanded=true;config().blackboard->get("g1_escape_commanded",commanded);
    const bool retry_unstarted=phase_==Phase::Recovery&&!commanded&&stopped_&&guard_at_<=recovery_started_;
    if(phase_!=Phase::Sensors)haltChildren();
    if(retry_unstarted){escape_used_=false;config().blackboard->set("g1_escape_used",false);}
    phase_=Phase::Sensors;stable_since_=-1.;
    config().blackboard->set("g1_escape_allowed",false);announce(state,reason);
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
    nlohmann::json value{{"state",state},{"reason",reason},{"attempts",attempts_},
        {"waiting_s",blocked_since_<0?0.:std::max(0.,node_->now().seconds()-blocked_since_)}};
    std::string intent;
    if(state=="escaping"&&config().blackboard->get("g1_escape_intent",intent)&&!intent.empty())
      value["escape"]=nlohmann::json::parse(intent);
    message.data=value.dump();
    publisher_->publish(message);
  }
  rclcpp::Node::SharedPtr node_;std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  recovery::Grid map_;std::string map_frame_,last_state_,last_reason_;
  std::vector<recovery::Point> body_;std::vector<geometry_msgs::msg::PoseStamped> requested_,map_goals_;
  recovery::SensorInterruption interruption_;
  recovery::StuckEvidence stuck_;
  geometry_msgs::msg::PoseStamped blocked_pose_,escape_anchor_;
  Phase phase_=Phase::Sensors;bool initialized_=false,map_checked_=false,healthy_=false,stopped_=false,sdk_error_=false,escape_used_=false,terminal_=false;
  double tolerance_=.1,wait_timeout_=0.,last_time_=0.,status_at_=-1e9,stable_since_=-1.,blocked_since_=-1.,
      settle_started_=0.,retry_at_=0.,last_publish_=-1e9,guard_at_=-1e9,recovery_started_=0.,progress_timeout_=6.;
  unsigned attempts_=0;
};

// Select from current geometry, not a remembered straight approach.
class CanEscape final : public BT::StatefulActionNode {
 public:
  CanEscape(const std::string& name,const BT::NodeConfiguration& config)
      :BT::StatefulActionNode(name,config) {
    node_=config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_=config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    nav2_util::declare_parameter_if_not_declared(node_,"enable_backup_recovery",rclcpp::ParameterValue(false));
    padded_=recoveryFootprint(node_);body_=recoveryFootprint(node_,"escape_body_footprint");
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor_.add_callback_group(group_,node_->get_node_base_interface());
    client_=node_->create_client<nav2_msgs::srv::GetCostmap>("/local_costmap/get_costmap",rmw_qos_profile_services_default,group_);
    raw_client_=node_->create_client<nav_msgs::srv::GetPlan>("/g1_navigation/check_escape",rmw_qos_profile_services_default,group_);
  }
  static BT::PortsList providedPorts(){return {BT::OutputPort<double>("dx"),BT::OutputPort<double>("dy")};}
  BT::NodeStatus onStart() override {
    if(!node_->get_parameter("enable_backup_recovery").as_bool())return deny("用户关闭了自动脱困");
    bool allowed=false;
    config().blackboard->get("g1_escape_allowed",allowed);
    if(!allowed)return deny("当前未站稳，不执行脱困");
    config().blackboard->set("g1_escape_used",false);
    candidates_ready_=false;choices_.clear();choice_=0;
    if(!client_->service_is_ready()||!raw_client_->service_is_ready()||!nav2_util::getCurrentPose(start_,*tf_,"odom","base_footprint",.1))return deny("当前地图、实测点检查或位姿不可用");
    requested_at_=steadySeconds();future_.emplace(client_->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>()));
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override {
    executor_.spin_some(std::chrono::milliseconds(2));
    if(raw_future_) {
      if(raw_future_->wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
        if(steadySeconds()-requested_at_<.4)return BT::NodeStatus::RUNNING;
        raw_client_->remove_pending_request(*raw_future_);raw_future_.reset();return deny("实测点脱困检查超时");
      }
      try {
        auto response=raw_future_->get();raw_future_.reset();
        if(response->plan.poses.size()==2)return approve();
      }catch(const std::exception&){raw_future_.reset();return deny("实测点脱困检查失败");}
      ++choice_;return checkNext();
    }
    if(future_->wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      if(steadySeconds()-requested_at_<.4)return BT::NodeStatus::RUNNING;
      client_->remove_pending_request(*future_);future_.reset();return deny("脱困地图查询超时");
    }
    nav2_msgs::msg::Costmap message;
    try {message=future_->get()->map;future_.reset();}
    catch(const std::exception&){future_.reset();return deny("脱困地图查询失败");}
    const auto& m=message.metadata;
    recovery::Grid grid;grid.width=m.size_x;grid.height=m.size_y;grid.resolution=m.resolution;
    grid.x=m.origin.position.x;grid.y=m.origin.position.y;grid.yaw=tf2::getYaw(m.origin.orientation);
    grid.occupied=254;grid.unknown=255;grid.cells.assign(message.data.begin(),message.data.end());
    const double age=(node_->now()-rclcpp::Time(m.update_time)).seconds();
    if(!grid.valid()||message.header.frame_id!="odom"||age<-.2||age>.4)return deny("脱困地图无效或过时");
    geometry_msgs::msg::PoseStamped pose;
    if(!nav2_util::getCurrentPose(pose,*tf_,"odom","base_footprint",.1))return deny("脱困位姿不可用");
    const double pose_age=(node_->now()-rclcpp::Time(pose.header.stamp)).seconds();
    if(pose_age<-.2||pose_age>.2||std::hypot(pose.pose.position.x-start_.pose.position.x,pose.pose.position.y-start_.pose.position.y)>.03||
        std::abs(angles::shortest_angular_distance(tf2::getYaw(start_.pose.orientation),tf2::getYaw(pose.pose.orientation)))>.05)
      return deny("脱困查询期间未站稳或位姿过时");
    const double x=pose.pose.position.x,y=pose.pose.position.y,yaw=tf2::getYaw(pose.pose.orientation);
    recovery::Point goal{x,y};geometry_msgs::msg::PoseStamped requested,transformed;
    if(config().blackboard->get("goal",requested)&&!requested.header.frame_id.empty()) {
      // The goal is fixed in map, not a historical odom pose. A task may live
      // longer than TF's cache; transform with the current map-to-odom link.
      requested.header.stamp.sec=0;requested.header.stamp.nanosec=0;
      if(nav2_util::transformPoseInTargetFrame(requested,transformed,*tf_,"odom",.1))
        goal={transformed.pose.position.x,transformed.pose.position.y};
    }
    if(!candidates_ready_) {
      choices_=recovery::escapeCandidates(grid,body_,padded_,x,y,yaw,goal);
      unsigned tried=0;config().blackboard->get("g1_escape_tried",tried);
      choices_.erase(std::remove_if(choices_.begin(),choices_.end(),[&](const auto& candidate) {
        return tried&(1u<<recovery::escapeSector(candidate.dx,candidate.dy));
      }),choices_.end());
      escape_start_=pose;choice_=0;candidates_ready_=true;
    }
    if(choices_.empty())return deny("当前周围没有通过完整扫掠检查的短移方向，保留目标等待");
    escape_grid_=std::move(grid);map_stamp_=rclcpp::Time(m.update_time).seconds();
    return checkNext();
  }
  void onHalted() override {
    if(future_)client_->remove_pending_request(*future_);
    if(raw_future_)raw_client_->remove_pending_request(*raw_future_);
    future_.reset();raw_future_.reset();
  }
 private:
  BT::NodeStatus checkNext() {
    if(choice_>=choices_.size())return deny("地图候选方向均未通过实测点检查，保留目标等待");
    geometry_msgs::msg::PoseStamped pose;
    if(node_->now().seconds()-map_stamp_>.3) {
      // Several raw candidates may be rejected. Refresh the costmap without
      // resetting choice_, otherwise every retry only tests the first few
      // directions and never reaches another safe exit.
      requested_at_=steadySeconds();
      future_.emplace(client_->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>()));
      return BT::NodeStatus::RUNNING;
    }
    if(!nav2_util::getCurrentPose(pose,*tf_,"odom","base_footprint",.1))
      return deny("候选检查期间位姿已过时");
    const double x=pose.pose.position.x,y=pose.pose.position.y,yaw=tf2::getYaw(pose.pose.orientation);
    if(std::hypot(x-escape_start_.pose.position.x,y-escape_start_.pose.position.y)>.03)
      return deny("候选检查期间未保持站稳");
    const auto& candidate=choices_[choice_];
    target_x_=escape_start_.pose.position.x+candidate.dx;target_y_=escape_start_.pose.position.y+candidate.dy;
    if(!recovery::escapePathFree(escape_grid_,body_,padded_,x,y,yaw,target_x_-x,target_y_-y,0.,nullptr,true)) {
      ++choice_;return checkNext();
    }
    auto request=std::make_shared<nav_msgs::srv::GetPlan::Request>();request->start=pose;request->goal=pose;
    request->goal.pose.position.x=target_x_;request->goal.pose.position.y=target_y_;
    checked_start_=pose;requested_at_=steadySeconds();
    raw_future_.emplace(raw_client_->async_send_request(request));return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus approve() {
    const double x=checked_start_.pose.position.x,y=checked_start_.pose.position.y,yaw=tf2::getYaw(checked_start_.pose.orientation);
    const double dx=std::cos(yaw)*(target_x_-x)+std::sin(yaw)*(target_y_-y);
    const double dy=-std::sin(yaw)*(target_x_-x)+std::cos(yaw)*(target_y_-y);
    setOutput("dx",dx);setOutput("dy",dy);
    config().blackboard->set("g1_escape_used",true);config().blackboard->set("g1_escape_reason",std::string{});
    unsigned tried=0;config().blackboard->get("g1_escape_tried",tried);
    config().blackboard->set("g1_escape_tried",tried|(1u<<recovery::escapeSector(target_x_-x,target_y_-y)));
    config().blackboard->set("g1_escape_intent",nlohmann::json{{"frame","odom"},
        {"stamp",rclcpp::Time(checked_start_.header.stamp).seconds()},
        {"start",{x,y,yaw}},{"target",{target_x_,target_y_}}}.dump());
    RCLCPP_WARN(node_->get_logger(),"持续卡住后脱困：机身方向 dx=%.2f, dy=%.2f m；先选最短安全出口",dx,dy);
    return BT::NodeStatus::SUCCESS;
  }
  BT::NodeStatus deny(const std::string& reason) {
    config().blackboard->set("g1_escape_reason",reason);
    if(reason!=last_denial_){RCLCPP_INFO(node_->get_logger(),"本次不脱困：%s",reason.c_str());last_denial_=reason;}
    return BT::NodeStatus::FAILURE;
  }
  rclcpp::Node::SharedPtr node_;std::shared_ptr<tf2_ros::Buffer> tf_;
  std::vector<recovery::Point> body_,padded_;geometry_msgs::msg::PoseStamped start_;
  rclcpp::CallbackGroup::SharedPtr group_;rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr client_;
  std::optional<rclcpp::Client<nav2_msgs::srv::GetCostmap>::FutureAndRequestId> future_;
  rclcpp::Client<nav_msgs::srv::GetPlan>::SharedPtr raw_client_;
  std::optional<rclcpp::Client<nav_msgs::srv::GetPlan>::FutureAndRequestId> raw_future_;
  recovery::Grid escape_grid_;std::vector<recovery::Escape> choices_;size_t choice_=0;
  bool candidates_ready_=false;
  geometry_msgs::msg::PoseStamped escape_start_,checked_start_;
  double map_stamp_=0.,target_x_=0.,target_y_=0.;
  double requested_at_=0.;std::string last_denial_;
};

class EscapeAction final : public nav2_behavior_tree::BtActionNode<nav2_msgs::action::BackUp> {
 public:
  EscapeAction(const std::string& name,const BT::NodeConfiguration& config)
      :BtActionNode<nav2_msgs::action::BackUp>(name,"escape",config) {}
  static BT::PortsList providedPorts() {
    return providedBasicPorts({BT::InputPort<double>("dx"),BT::InputPort<double>("dy")});
  }
  void on_tick() override {
    if(!getInput("dx",goal_.target.x)||!getInput("dy",goal_.target.y))throw BT::RuntimeError("Missing escape vector");
    goal_.target.z=0.;goal_.speed=recovery::escapeMaxSpeed;goal_.time_allowance=rclcpp::Duration::from_seconds(recovery::escapeMaxTime);
    config().blackboard->set("g1_escape_commanded",false);
    increment_recovery_count();
  }
  void on_wait_for_result(std::shared_ptr<const nav2_msgs::action::BackUp::Feedback> feedback) override {
    if(feedback)config().blackboard->set("g1_escape_commanded",true);
  }
};
}  // namespace g1_navigation

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<g1_navigation::NavigationSupervisor>("G1NavigationSupervisor");
  factory.registerNodeType<g1_navigation::CanEscape>("G1CanEscape");
  factory.registerNodeType<g1_navigation::EscapeAction>("G1Escape");
}
