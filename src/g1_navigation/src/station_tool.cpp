// Reuse RViz's native click-and-drag PoseTool. This tool only marks a pose;
// it never publishes a navigation goal or velocity command.
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>
#include <rviz_rendering/objects/arrow.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace g1_navigation {
class StationTool : public rviz_default_plugins::tools::PoseTool {
 public:
  StationTool() {shortcut_key_='s';}
  void onInitialize() override {
    PoseTool::onInitialize();setName("Mark Station");
    arrow_->setColor(1.f,.65f,.08f,1.f);
    auto node=context_->getRosNodeAbstraction().lock()->get_raw_node();
    clock_=node->get_clock();
    pub_=node->create_publisher<geometry_msgs::msg::PoseStamped>("/g1_navigation/station_pose",rclcpp::QoS(1));
  }
  void activate() override {
    PoseTool::activate();setStatus("Mark position and heading only. Save with: start.sh points teach NAME");
  }
 protected:
  void onPoseSet(double x,double y,double yaw) override {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id=context_->getFixedFrame().toStdString();pose.header.stamp=clock_->now();
    pose.pose.position.x=x;pose.pose.position.y=y;pose.pose.orientation=orientationAroundZAxis(yaw);
    pub_->publish(pose);
  }
 private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
};
}
PLUGINLIB_EXPORT_CLASS(g1_navigation::StationTool,rviz_common::Tool)
