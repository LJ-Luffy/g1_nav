#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <optional>
#include <nlohmann/json.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav2_behaviors/timed_behavior.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_msgs/srv/get_costmap.hpp>
#include <nav_msgs/srv/get_plan.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_util/robot_utils.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include "navigation_recovery_geometry.hpp"
#include "escape_attempts.hpp"

namespace g1_navigation {
// Reuse Nav2's lifecycle/action/cancellation machinery. This behavior runs
// only in the supervisor's mutually exclusive recovery branch. Its output
// goes through the SAME smoother and raw-point stopping gate as navigation.
class G1Escape final : public nav2_behaviors::TimedBehavior<nav2_msgs::action::BackUp> {
 public:
  void onConfigure() override {
    auto node=node_.lock();if(!node)throw std::runtime_error("Escape node expired");
    const auto read=[&](const std::string& key) {
      nav2_util::declare_parameter_if_not_declared(node,key,rclcpp::ParameterValue(std::string{}));
      std::vector<geometry_msgs::msg::Point> points;
      if(!nav2_costmap_2d::makeFootprintFromString(node->get_parameter(key).as_string(),points)||points.size()<3)
        throw std::runtime_error("Invalid escape footprint");
      std::vector<recovery::Point> out;for(const auto& p:points)out.emplace_back(p.x,p.y);return out;
    };
    body_=read("escape_body_footprint");padded_=read("recovery_footprint");
    group_=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor_.add_callback_group(group_,node->get_node_base_interface());
    client_=node->create_client<nav2_msgs::srv::GetCostmap>("/local_costmap/get_costmap",rmw_qos_profile_services_default,group_);
    raw_client_=node->create_client<nav_msgs::srv::GetPlan>("/g1_navigation/check_escape",rmw_qos_profile_services_default,group_);
    outcome_pub_=rclcpp::create_publisher<std_msgs::msg::String>(
        node,"/g1_navigation/escape_status",rclcpp::QoS(16).reliable().transient_local());
  }
  nav2_behaviors::Status onRun(const std::shared_ptr<const nav2_msgs::action::BackUp::Goal> goal) override {
    stopRobot();clearRequest();grid_={};last_speed_=0.;raw_approved_=false;progress_={};pose_interruption_={};
    endpoint_blocked_since_.reset();
    outcome_sent_=false;goal_id_=recovery::escapeGoalId(action_server_->get_current_goal_id());
    if(!std::isfinite(goal->target.x+goal->target.y+goal->speed)||goal->target.z!=0||
        goal->speed<=0||goal->speed>recovery::escapeMaxSpeed+1e-6)return fail("脱困请求参数无效",false);
    if(!client_->service_is_ready()||!raw_client_->service_is_ready()||!current(initial_))
      return fail("脱困地图、原始点服务或当前位姿未就绪");
    const double yaw=tf2::getYaw(initial_.pose.orientation);
    target_x_=goal->target.x;target_y_=goal->target.y;
    const double distance=std::hypot(target_x_-initial_.pose.position.x,target_y_-initial_.pose.position.y);
    if(distance<recovery::escapeMinDistance-1e-6||distance>recovery::escapeMaxDistance+.01)
      return fail("脱困启动位姿已偏离候选范围，重新检查出口");
    initial_yaw_=yaw;speed_=std::min(recovery::escapeMaxSpeed,double(goal->speed));
    const double allowance=rclcpp::Duration(goal->time_allowance).seconds();
    end_=clock_->now().seconds()+(allowance>0?std::min(recovery::escapeMaxTime,allowance):recovery::escapeMaxTime);last_cycle_=clock_->now().seconds();
    request();
    auto check=std::make_shared<nav_msgs::srv::GetPlan::Request>();check->start=check->goal=initial_;
    check->goal.pose.position.x=target_x_;check->goal.pose.position.y=target_y_;
    raw_requested_at_=steady();raw_future_.emplace(raw_client_->async_send_request(check));
    return nav2_behaviors::Status::SUCCEEDED;
  }
  nav2_behaviors::Status onCycleUpdate() override {
    executor_.spin_some(std::chrono::milliseconds(2));
    const double now=clock_->now().seconds();
    if(raw_future_) {
      if(raw_future_->wait_for(std::chrono::seconds(0))==std::future_status::ready) {
        try {raw_approved_=raw_future_->get()->plan.poses.size()==2;raw_future_.reset();}
        catch(const std::exception&){raw_future_.reset();return fail("脱困原始点复核服务异常");}
        if(!raw_approved_)return fail("脱困启动前的完整原始点扫掠未通过");
      }else if(steady()-raw_requested_at_>.4)return fail("脱困原始点复核超时");
    }
    if(future_&&future_->wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      try {
      const auto message=future_->get()->map;future_.reset();const auto& m=message.metadata;
      grid_.width=m.size_x;grid_.height=m.size_y;grid_.resolution=m.resolution;
      grid_.x=m.origin.position.x;grid_.y=m.origin.position.y;grid_.yaw=tf2::getYaw(m.origin.orientation);
      grid_.occupied=254;grid_.unknown=255;grid_.cells.assign(message.data.begin(),message.data.end());
      map_stamp_=rclcpp::Time(m.update_time).seconds();
      if(message.header.frame_id!=global_frame_)return fail("脱困地图坐标系不符");
      if(!grid_.valid())return fail("脱困地图无效");
      }catch(const std::exception& error){return fail(error.what());}
    }
    if(now<last_cycle_)return fail("脱困期间时钟跳变");
    if(now>end_)return fail("脱困达到总时限",false);
    if(!raw_approved_)return waitForData(now);
    if(future_&&steady()-requested_at_>.4)return fail("脱困地图查询超时");
    if(!grid_.valid())return waitForData(now);
    if(now-map_stamp_<-.2||now-map_stamp_>.4) {
      if(!future_)request();
      return waitForData(now);
    }
    geometry_msgs::msg::PoseStamped pose;
    if(!current(pose)) {
      // Stop immediately, but retain the same checked endpoint across a short
      // TF gap, just as the supervisor retains the Action on sensor gaps.
      if(pose_interruption_.retain(false,true,steady()))return waitForData(now);
      return fail("脱困里程计位姿持续无效");
    }
    pose_interruption_.retain(true,true,steady());
    const double yaw=tf2::getYaw(pose.pose.orientation);
    const double yaw_error=std::atan2(std::sin(initial_yaw_-yaw),std::cos(initial_yaw_-yaw));
    if(std::abs(yaw_error)>.15)
      return fail("脱困期间朝向漂移过大",false);
    const double x=pose.pose.position.x,y=pose.pose.position.y,dx=target_x_-x,dy=target_y_-y;
    const double remaining=std::hypot(dx,dy);
    if(remaining<=.025&&recovery::poseFree(grid_,padded_,x,y,yaw)) {
      stopRobot();outcome(false,"短移完成");return nav2_behaviors::Status::SUCCEEDED;
    }
    if(remaining<1e-4)return fail("脱困终点的规划轮廓仍被阻挡",false);
    if(!progress_.update(remaining,now))
      return fail("脱困4秒未向出口接近1厘米，停止并有界重试本方向");
    std::string rejection;
    if(!recovery::escapePathFree(grid_,body_,padded_,x,y,yaw,dx,dy,0.,&rejection,true)) {
      // An update may add a padded overlap at the endpoint. Stop and check
      // fresh geometry before counting this temporary change as a failure.
      if(rejection=="padded_endpoint") {
        const double wall=steady();
        if(!endpoint_blocked_since_) {
          endpoint_blocked_since_=wall;
          RCLCPP_INFO(logger_,"短移出口边距暂时受阻，停车复核当前出口");
        }
        if(wall-*endpoint_blocked_since_<.6) {
          if(!future_)request();
          return waitForData(now);
        }
      }
      RCLCPP_WARN(logger_,"Escape grid rejection=%s, pose=(%.4f,%.4f,%.4f), target=(%.4f,%.4f), map_age=%.3f",
          rejection.c_str(),x,y,yaw,target_x_,target_y_,now-map_stamp_);
      return fail("脱困扫掠出现障碍或重叠未减少");
    }
    endpoint_blocked_since_.reset();
    const double dt=std::clamp(now-last_cycle_,0.,.15);last_cycle_=now;
    last_speed_=std::min({speed_,last_speed_+.5*dt,std::sqrt(2*.5*remaining)});
    auto command=std::make_unique<geometry_msgs::msg::Twist>();
    command->linear.x=last_speed_*(std::cos(yaw)*dx+std::sin(yaw)*dy)/remaining;
    command->linear.y=last_speed_*(-std::sin(yaw)*dx+std::cos(yaw)*dy)/remaining;
    if(recovery::escapePathFree(grid_,body_,padded_,x,y,yaw,dx,dy,yaw_error,nullptr,true))
      command->angular.z=std::clamp(yaw_error,-.12,.12);
    vel_pub_->publish(std::move(command));
    auto feedback=std::make_shared<nav2_msgs::action::BackUp::Feedback>();
    feedback->distance_traveled=std::hypot(x-initial_.pose.position.x,y-initial_.pose.position.y);
    action_server_->publish_feedback(feedback);
    if(!future_)request();
    return nav2_behaviors::Status::RUNNING;
  }
  void onActionCompletion() override {clearRequest();}
  void onCleanup() override {clearRequest();client_.reset();raw_client_.reset();outcome_pub_.reset();}
 private:
  nav2_behaviors::Status waitForData(double now) {
    stopRobot();last_speed_=0.;last_cycle_=now;
    return nav2_behaviors::Status::RUNNING;
  }
  static double steady() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  bool current(geometry_msgs::msg::PoseStamped& pose) {
    if(!nav2_util::getCurrentPose(pose,*tf_,global_frame_,robot_base_frame_,.1))return false;
    const double age=(clock_->now()-rclcpp::Time(pose.header.stamp)).seconds();return age>=-.2&&age<=.2;
  }
  void outcome(bool retryable,const char* reason) {
    if(outcome_sent_||!outcome_pub_)return;
    outcome_sent_=true;std_msgs::msg::String message;
    message.data=nlohmann::json{{"goal_id",goal_id_},{"retryable",retryable},{"reason",reason}}.dump();
    outcome_pub_->publish(message);
  }
  nav2_behaviors::Status fail(const char* reason,bool retryable=true) {
    stopRobot();outcome(retryable,reason);RCLCPP_WARN(logger_,"%s",reason);return nav2_behaviors::Status::FAILED;
  }
  void request() {requested_at_=steady();future_.emplace(client_->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>()));}
  void clearRequest() {
    if(future_&&client_){client_->remove_pending_request(*future_);}
    future_.reset();
    if(raw_future_&&raw_client_){raw_client_->remove_pending_request(*raw_future_);}
    raw_future_.reset();
  }
  std::vector<recovery::Point> body_,padded_;recovery::Grid grid_;
  geometry_msgs::msg::PoseStamped initial_;
  rclcpp::CallbackGroup::SharedPtr group_;rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr client_;
  rclcpp::Client<nav_msgs::srv::GetPlan>::SharedPtr raw_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr outcome_pub_;
  std::string goal_id_;bool outcome_sent_=false;
  std::optional<rclcpp::Client<nav2_msgs::srv::GetCostmap>::FutureAndRequestId> future_;
  std::optional<rclcpp::Client<nav_msgs::srv::GetPlan>::FutureAndRequestId> raw_future_;
  bool raw_approved_=false;
  recovery::EscapeProgress progress_;
  recovery::SensorInterruption pose_interruption_;
  std::optional<double> endpoint_blocked_since_;
  double raw_requested_at_=0.;
  double target_x_=0,target_y_=0,initial_yaw_=0,speed_=0,end_=0,last_cycle_=0,last_speed_=0,map_stamp_=-1e9,requested_at_=0;
};
}
PLUGINLIB_EXPORT_CLASS(g1_navigation::G1Escape,nav2_core::Behavior)
