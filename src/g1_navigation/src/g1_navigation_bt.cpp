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
#include <behaviortree_cpp_v3/condition_node.h>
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
#include "escape_attempts.hpp"

namespace g1_navigation {

inline double steadySeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline std::shared_ptr<recovery::EscapeAttempts> escapeAttempts(const BT::Blackboard::Ptr& board) {
  std::shared_ptr<recovery::EscapeAttempts> attempts;
  if(!board->get("g1_escape_attempts",attempts)||!attempts) {
    attempts=std::make_shared<recovery::EscapeAttempts>();board->set("g1_escape_attempts",attempts);
  }
  return attempts;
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

class KeepFollowing final : public BT::ConditionNode {
 public:
  KeepFollowing(const std::string& name,const BT::NodeConfiguration& config)
      :BT::ConditionNode(name,config),node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")) {}
  static BT::PortsList providedPorts(){return {BT::InputPort<nav_msgs::msg::Path>("path")};}
  BT::NodeStatus tick() override {
    bool tracked=false;
    config().blackboard->get("g1_route_found",tracked);
    const auto path=getInput<nav_msgs::msg::Path>("path");
    if(!tracked||!path||path.value().poses.empty())return BT::NodeStatus::FAILURE;
    const double age=(node_->now()-rclcpp::Time(path.value().header.stamp)).seconds();
    // Give the 1 Hz planner two more attempts while FollowPath continues
    // checking local trajectories and the output gate checks measured points.
    return age>=0.&&age<3.?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  }
 private:
  rclcpp::Node::SharedPtr node_;
};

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
            const auto value=nlohmann::json::parse(message->data);healthy_=true;sdk_error_=false;bool collision=false;
            for(const auto& reason:value.at("blocked")) {
              const std::string r=reason;
              if(r=="odom"||r=="cloud"||r=="marking"||r=="localization"||r=="obstacle_geometry"||
                 r=="obstacle_geometry_stale"||r=="measured_velocity_invalid"||r=="control_processing_timeout")healthy_=false;
              if(r=="collision_stopping_distance")collision=true;
            }
            if(collision) {
              const double now=steadySeconds();
              if(phase_==Phase::Following)last_guard_hit_=now;
              if(guard_at_<0.)guard_at_=now;
            }else guard_at_=-1e9;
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
      terminal_=false;interruption_={};recent_guard_failure_=false;last_guard_hit_=-1e9;
      blocked_since_=-1.;attempts_=0;stable_since_=-1.;escape_used_=false;
      stuck_={};terminal_progress_={};
      config().blackboard->set("g1_escape_used",false);
      config().blackboard->set("g1_escape_attempts",std::make_shared<recovery::EscapeAttempts>());
      config().blackboard->set("g1_escape_allowed",false);
      config().blackboard->set("g1_escape_reason",std::string{});
      config().blackboard->set("g1_escape_intent",std::string{});
      config().blackboard->set("path",nav_msgs::msg::Path());
      config().blackboard->set("g1_route_found",false);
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
      config().blackboard->set("g1_final_goal",map_goals_.back());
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
        config().blackboard->set("g1_escape_attempts",std::make_shared<recovery::EscapeAttempts>());
      }
    }
    if(phase_==Phase::Sensors) {
      stuck_={};terminal_progress_={};
      // Health/freshness has already passed above; do not add a fixed delay
      // to every new target. The downstream velocity gate remains unchanged.
      phase_=Phase::Following;
    }
    if(wait_timeout_>0&&blocked_since_>=0&&now-blocked_since_>wait_timeout_)
      return fail("blocked_timeout","堵路等待已达到用户设置的时限");
    if(phase_==Phase::Following) {
      announce("following","规划与跟踪目标");
      const auto result=children_nodes_[0]->executeTick();
      nav_msgs::msg::Path route;
      if(!config().blackboard->get<bool>("g1_route_found")&&
         config().blackboard->get("path",route)&&!route.poses.empty())
        config().blackboard->set("g1_route_found",true);
      if(result==BT::NodeStatus::SUCCESS){terminal_=true;announce("arrived","本次跟踪完成");return result;}
      if(result==BT::NodeStatus::RUNNING) {
        auto pending=requested_;
        if(multiple)config().blackboard->get("remaining_goals",pending);
        geometry_msgs::msg::PoseStamped final_pose;
        if(pending.size()==1&&nav2_util::getCurrentPose(final_pose,*tf_,map_frame_,"base_footprint",.20)) {
          const auto& goal=map_goals_.back().pose;
          const double distance=std::hypot(final_pose.pose.position.x-goal.position.x,final_pose.pose.position.y-goal.position.y);
          if(distance<=std::max(.15,2*tolerance_)) {
            double radius=0.;for(const auto& p:body_)radius=std::max(radius,std::hypot(p.first,p.second));
            const double angle=angles::shortest_angular_distance(tf2::getYaw(final_pose.pose.orientation),tf2::getYaw(goal.orientation));
            if(!terminal_progress_.update(std::hypot(distance,radius*angle),now,2*progress_timeout_))
              return fail("goal_pose_unsettled","目标附近持续微调却未改善位姿、无法按要求精度停稳；已停止本次任务");
          }else terminal_progress_={};
        }
        return result;
      }
      haltChild(0);config().blackboard->set("path",nav_msgs::msg::Path());++attempts_;
      ++stuck_.failures;
      recent_guard_failure_=config().blackboard->get<bool>("g1_route_found")&&wall-last_guard_hit_<1.5;
      last_guard_hit_=-1e9;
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
      // A collision stop followed by controller failure can leave the robot in
      // the same blocked pose. Check the live map for an exit after settling.
      const bool blocked_stand=have_goal_pose&&!recovery::poseFree(map_,body_,
          current_map.pose.position.x,current_map.pose.position.y,tf2::getYaw(current_map.pose.orientation));
      const bool can_recover=stuck_.needsRecovery(now,progress_timeout_,
          blocked_stand||(stopped_&&recent_guard_failure_));
      const bool near_goal=have_goal_pose&&!recovery::translationRecoveryNeeded(
          std::hypot(current_map.pose.position.x-map_goals_.back().pose.position.x,
                     current_map.pose.position.y-map_goals_.back().pose.position.y),tolerance_,
          can_recover&&(blocked_stand||(stuck_.failures>=3&&stuck_.needsRecovery(now,2*progress_timeout_))));
      if(!current_pose||!have_goal_pose||near_goal||!can_recover) {
        config().blackboard->set("g1_escape_allowed",false);
        phase_=Phase::Waiting;
        retry_at_=now+(config().blackboard->get<bool>("g1_route_found")&&stopped_?0.:1.);
        announce("waiting_route",near_goal?"目标附近优先调整位姿；尚无持续失败和无进展的证据，不启动脱困":
            "先重规划原目标；尚无持续卡住证据，不启动脱困");
        return BT::NodeStatus::RUNNING;
      }
      config().blackboard->set("g1_escape_allowed",true);
      auto pending=requested_;
      if(multiple)config().blackboard->get("remaining_goals",pending);
      if(pending.empty())pending=requested_;
      config().blackboard->set("g1_escape_route_goal",pending.front());
      phase_=Phase::Recovery;recovery_started_=wall;
    }
    if(phase_==Phase::Recovery) {
      // The final gate stops immediately. Keep the same checked exit through
      // a short stance change; cancel the attempt if the stop persists.
      constexpr double escape_guard_hold_seconds=.60;
      bool active_escape=false;config().blackboard->get("g1_escape_used",active_escape);
      if(active_escape&&guard_at_>=0.&&wall-std::max(guard_at_,recovery_started_)>=escape_guard_hold_seconds&&
          children_nodes_[1]->status()==BT::NodeStatus::RUNNING) {
        config().blackboard->set("g1_escape_protected_stop",true);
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
      haltChild(1);config().blackboard->set("g1_escape_allowed",false);
      if(result==BT::NodeStatus::SUCCESS) {
        phase_=Phase::RecoveryHandoff;handoff_started_=wall;
        announce("waiting_route","短移结束，等待新的里程计停稳反馈");
        return BT::NodeStatus::RUNNING;
      }
      phase_=Phase::Waiting;retry_at_=now+(recent_guard_failure_&&!used?.3:2.);
    }
    if(phase_==Phase::RecoveryHandoff) {
      // The result can arrive while the last step is carrying the body
      // sideways. Observe a stopped sample after the escape has ended.
      if(stopped_&&status_at_>handoff_started_) {
        phase_=Phase::Following;announce("following","短移已停稳，恢复原目标规划与跟踪");
      }else if(wall-handoff_started_>=2.) {
        phase_=Phase::Waiting;retry_at_=now;
        announce("waiting_route","短移后停稳反馈超时，重新检查原目标与通路");
      }
      return BT::NodeStatus::RUNNING;
    }
    if(phase_==Phase::Waiting) {
      std::string denied;config().blackboard->get("g1_escape_reason",denied);
      announce("waiting_route","保留原目标，等待重试；可取消或换目标"+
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
  enum class Phase {Sensors,Following,Settling,Recovery,RecoveryHandoff,Waiting};
  BT::NodeStatus fail(const std::string& state,const std::string& reason) {
    terminal_=true;
    haltChildren();config().blackboard->set("g1_escape_allowed",false);announce(state,reason,true);
    return BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus pause(const std::string& state,const std::string& reason) {
    bool commanded=true;config().blackboard->get("g1_escape_commanded",commanded);
    const bool retry_unstarted=phase_==Phase::Recovery&&!commanded&&stopped_&&guard_at_<=recovery_started_;
    if(phase_!=Phase::Sensors)haltChildren();
    if(retry_unstarted)config().blackboard->set("g1_escape_used",false);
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
    const auto budget=escapeAttempts(config().blackboard);
    value["escape_spent_mask"]=budget->spent;
    value["escape_attempts_started"]=budget->started;
    value["escape_attempt_limit"]=budget->limit;
    value["escape_exhausted_mask"]=budget->exhausted();
    value["escape_transient_failures"]=budget->transient;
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
  recovery::EscapeProgress terminal_progress_;
  geometry_msgs::msg::PoseStamped blocked_pose_,escape_anchor_;
  Phase phase_=Phase::Sensors;bool initialized_=false,map_checked_=false,healthy_=false,stopped_=false,sdk_error_=false,escape_used_=false,terminal_=false;
  double tolerance_=.1,wait_timeout_=0.,last_time_=0.,status_at_=-1e9,stable_since_=-1.,blocked_since_=-1.,
      settle_started_=0.,retry_at_=0.,last_publish_=-1e9,guard_at_=-1e9,recovery_started_=0.,progress_timeout_=6.;
  bool recent_guard_failure_=false;
  double handoff_started_=0.,last_guard_hit_=-1e9;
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
  static BT::PortsList providedPorts(){return {BT::OutputPort<double>("dx"),BT::OutputPort<double>("dy"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("start")};}
  BT::NodeStatus onStart() override {
    if(!node_->get_parameter("enable_backup_recovery").as_bool())return deny("用户关闭了自动脱困");
    if(escapeAttempts(config().blackboard)->started>=recovery::EscapeAttempts::limit)
      return deny("本次卡住已尝试3次脱困且未恢复有效行进；停止重复短移，继续重规划原目标");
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
    if(pose_age<-.2||pose_age>.2)return deny("脱困查询期间位姿过时");
    const double x=pose.pose.position.x,y=pose.pose.position.y,yaw=tf2::getYaw(pose.pose.orientation);
    recovery::Point goal{x,y};double goal_yaw=std::numeric_limits<double>::quiet_NaN();
    geometry_msgs::msg::PoseStamped requested,transformed;
    if((config().blackboard->get("g1_escape_route_goal",requested)||config().blackboard->get("goal",requested))&&
       !requested.header.frame_id.empty()) {
      // The goal is fixed in map, not a historical odom pose. A task may live
      // longer than TF's cache; transform with the current map-to-odom link.
      requested.header.stamp.sec=0;requested.header.stamp.nanosec=0;
      if(nav2_util::transformPoseInTargetFrame(requested,transformed,*tf_,"odom",.1)) {
        goal={transformed.pose.position.x,transformed.pose.position.y};
        goal_yaw=tf2::getYaw(transformed.pose.orientation);
      }
    }
    if(!candidates_ready_) {
      std::string reason;
      choices_=recovery::escapeCandidates(grid,body_,padded_,x,y,yaw,goal,&reason,goal_yaw);
      if(choices_.empty()) {
        if(reason=="clear_start")return deny("当前位置附近无占据障碍，等待路线或目标解除阻挡，不执行无目的短移");
        if(reason=="unknown_start")return deny("当前位置的机身范围包含未知区域，保留目标等待有效地图");
        return deny("当前地图周围没有通过完整扫掠检查的短移方向，保留目标等待");
      }
      const auto budget=escapeAttempts(config().blackboard);
      const double wall=steadySeconds();
      bool cooling=false;
      choices_.erase(std::remove_if(choices_.begin(),choices_.end(),[&](const auto& candidate) {
        const unsigned sector=recovery::escapeSector(candidate.dx,candidate.dy);
        if(!(budget->exhausted()&(1u<<sector))&&!budget->available(sector,wall))cooling=true;
        return !budget->available(sector,wall);
      }),choices_.end());
      // A cooldown may expire during replanning/settling. Prefer a different
      // available direction after a failed attempt, retaining geometric order
      // among equally tried directions and keeping the only exit retryable.
      std::stable_sort(choices_.begin(),choices_.end(),[&](const auto& a,const auto& b) {
        return budget->transient[recovery::escapeSector(a.dx,a.dy)] <
               budget->transient[recovery::escapeSector(b.dx,b.dy)];
      });
      if(choices_.empty())return deny(cooling?"地图有短移候选；临时数据故障后的方向正在冷却，稍后重查":
          "地图有短移候选，但这些方向的尝试预算已耗尽；保留目标等待，可取消或换目标");
      escape_start_=pose;choice_=0;candidates_ready_=true;
    }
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
    auto exit=checked_start_;exit.pose.position.x=target_x_;exit.pose.position.y=target_y_;
    setOutput("start",exit);
    config().blackboard->set("g1_escape_used",true);config().blackboard->set("g1_escape_reason",std::string{});
    config().blackboard->set("g1_escape_sector",recovery::escapeSector(target_x_-x,target_y_-y));
    config().blackboard->set("g1_escape_intent",nlohmann::json{{"frame","odom"},
        {"stamp",rclcpp::Time(checked_start_.header.stamp).seconds()},
        {"start",{x,y,yaw}},{"target",{target_x_,target_y_}}}.dump());
    bool route_found=false;config().blackboard->get("g1_route_found",route_found);
    if(route_found)RCLCPP_WARN(node_->get_logger(),"持续卡住后脱困：机身方向 dx=%.2f, dy=%.2f m；优先选择能转向目标的安全出口",dx,dy);
    else RCLCPP_INFO(node_->get_logger(),"脱困候选 dx=%.2f, dy=%.2f m；尚未移动，先试算到原目标的路线",dx,dy);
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
      :BtActionNode<nav2_msgs::action::BackUp>(name,"escape",config) {
    rclcpp::SubscriptionOptions options;options.callback_group=callback_group_;
    outcome_sub_=node_->create_subscription<std_msgs::msg::String>("/g1_navigation/escape_status",
        rclcpp::QoS(16).reliable().transient_local(),[this](std_msgs::msg::String::ConstSharedPtr message) {
          try {
            const auto value=nlohmann::json::parse(message->data);
            const auto id=value.at("goal_id").get<std::string>();
            if(id.size()!=32)return;
            if(outcomes_.size()>32)outcomes_.clear();
            outcomes_[id]={value.at("retryable").get<bool>(),value.at("reason").get<std::string>()};
          }catch(const std::exception&){}
        },options);
  }
  static BT::PortsList providedPorts() {
    return providedBasicPorts({BT::InputPort<geometry_msgs::msg::PoseStamped>("target")});
  }
  void on_tick() override {
    geometry_msgs::msg::PoseStamped target;
    if(!getInput("target",target)||target.header.frame_id!="odom"||
       !std::isfinite(target.pose.position.x+target.pose.position.y))
      throw BT::RuntimeError("Missing finite odom escape target");
    // G1Escape uses BackUp's transport, but its target is a fixed odom point.
    // Re-anchoring a body vector at Action startup disagrees with the raw guard.
    goal_.target.x=target.pose.position.x;goal_.target.y=target.pose.position.y;
    goal_.target.z=0.;goal_.speed=recovery::escapeMaxSpeed;goal_.time_allowance=rclcpp::Duration::from_seconds(recovery::escapeMaxTime);
    config().blackboard->set("g1_escape_commanded",false);
    config().blackboard->set("g1_escape_protected_stop",false);
    budget_=escapeAttempts(config().blackboard);
    if(!budget_->begin()) {
      should_send_goal_=false;
      config().blackboard->set("g1_escape_used",false);
      config().blackboard->set("g1_escape_reason",std::string("本次卡住的3次脱困预算已用完，等待通路恢复"));
      return;
    }
    sector_=config().blackboard->get<unsigned>("g1_escape_sector");active_=true;
    increment_recovery_count();
  }
  void on_wait_for_result(std::shared_ptr<const nav2_msgs::action::BackUp::Feedback> feedback) override {
    if(feedback)config().blackboard->set("g1_escape_commanded",true);
  }
  BT::NodeStatus on_success() override {
    finish(false,"短移完成",true);config().blackboard->set("g1_escape_reason",std::string{});
    return BT::NodeStatus::SUCCESS;
  }
  BT::NodeStatus on_aborted() override {
    const auto found=outcomes_.find(recovery::escapeGoalId(result_.goal_id));
    if(found!=outcomes_.end())finish(found->second.first,found->second.second);
    else finish(true,"脱困结果缺少匹配的原因记录");
    return BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus on_cancelled() override {
    bool protected_stop=false;config().blackboard->get("g1_escape_protected_stop",protected_stop);
    finish(true,protected_stop?"最终障碍保护暂停本次尝试，重新检查方向":"脱困动作被中断");
    return BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus tick() override {
    const auto result=BtActionNode::tick();
    // Goal acknowledgement/result timeouts in Humble bypass result hooks.
    if(result==BT::NodeStatus::FAILURE&&active_)finish(true,"脱困动作服务未返回有效结果");
    return result;
  }
  void halt() override {
    BtActionNode::halt();
    if(active_)on_cancelled();
  }
 private:
  void finish(bool retryable,const std::string& reason,bool completed=false) {
    if(!active_)return;
    active_=false;
    if(completed)budget_->complete(sector_);else budget_->finish(sector_,retryable,steadySeconds());
    config().blackboard->set("g1_escape_reason",reason+(completed?"":retryable?"；冷却后重新检查":"；停止重试本方向"));
    RCLCPP_INFO(node_->get_logger(),"脱困结果 sector=%u completed=%s retryable=%s spent=%u exhausted=%u: %s",
        sector_,completed?"true":"false",retryable?"true":"false",budget_->spent,budget_->exhausted(),reason.c_str());
  }
  bool active_=false;unsigned sector_=0;
  std::shared_ptr<recovery::EscapeAttempts> budget_;
  std::unordered_map<std::string,std::pair<bool,std::string>> outcomes_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr outcome_sub_;
};
}  // namespace g1_navigation

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<g1_navigation::NavigationSupervisor>("G1NavigationSupervisor");
  factory.registerNodeType<g1_navigation::KeepFollowing>("G1KeepFollowing");
  factory.registerNodeType<g1_navigation::CanEscape>("G1CanEscape");
  factory.registerNodeType<g1_navigation::EscapeAction>("G1Escape");
}
