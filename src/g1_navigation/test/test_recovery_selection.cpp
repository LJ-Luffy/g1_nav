#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <thread>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav2_msgs/srv/get_costmap.hpp>
#include <nav_msgs/srv/get_plan.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

TEST(RecoverySelection, RefreshesStaleMapWithoutRetestingRejectedDirections) {
  if(!rclcpp::ok())rclcpp::init(0,nullptr);
  auto fixture=std::make_shared<rclcpp::Node>("escape_selection_fixture");
  auto node=std::make_shared<rclcpp::Node>("escape_selection_bt",
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("enable_backup_recovery",true),
        rclcpp::Parameter("recovery_footprint","[[0.175,0.3],[0.175,-0.3],[-0.175,-0.3],[-0.175,0.3]]"),
        rclcpp::Parameter("escape_body_footprint","[[0.1,0.225],[0.1,-0.225],[-0.1,-0.225],[-0.1,0.225]]")}));
  auto buffer=std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf2_ros::TransformListener listener(*buffer);
  tf2_ros::TransformBroadcaster broadcaster(fixture);
  auto timer=fixture->create_wall_timer(std::chrono::milliseconds(25),[&] {
    geometry_msgs::msg::TransformStamped t;t.header.frame_id="odom";t.child_frame_id="base_footprint";
    t.header.stamp=fixture->now();t.transform.translation.x=2.;t.transform.translation.y=2.;t.transform.rotation.w=1.;
    broadcaster.sendTransform(t);
  });
  std::atomic<int> map_calls{0},raw_calls{0};
  auto map_service=fixture->create_service<nav2_msgs::srv::GetCostmap>("/local_costmap/get_costmap",
      [&](const nav2_msgs::srv::GetCostmap::Request::SharedPtr,
          nav2_msgs::srv::GetCostmap::Response::SharedPtr response) {
    ++map_calls;auto& m=response->map;m.header.frame_id="odom";m.header.stamp=fixture->now();
    m.metadata.size_x=m.metadata.size_y=100;m.metadata.resolution=.05;m.metadata.origin.orientation.w=1.;
    m.metadata.update_time=m.header.stamp;m.data.assign(10000,0);m.data[46*100+40]=254;
  });
  auto raw_service=fixture->create_service<nav_msgs::srv::GetPlan>("/g1_navigation/check_escape",
      [&](const nav_msgs::srv::GetPlan::Request::SharedPtr request,
          nav_msgs::srv::GetPlan::Response::SharedPtr response) {
    const int call=++raw_calls;
    // Force total candidate validation past the original 0.4 s snapshot age.
    std::this_thread::sleep_for(std::chrono::milliseconds(90));
    if(call>=7)response->plan.poses={request->start,request->goal};
  });
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(fixture);
  std::thread spin([&]{executor.spin();});
  struct Cleanup {
    rclcpp::executors::SingleThreadedExecutor& executor;std::thread& thread;
    ~Cleanup(){executor.cancel();if(thread.joinable())thread.join();}
  } cleanup{executor,spin};
  const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(4);
  while(!buffer->canTransform("odom","base_footprint",tf2::TimePointZero) &&
        std::chrono::steady_clock::now()<limit)std::this_thread::sleep_for(std::chrono::milliseconds(20));
  ASSERT_TRUE(buffer->canTransform("odom","base_footprint",tf2::TimePointZero));
  auto board=BT::Blackboard::create();board->set("node",node);board->set("tf_buffer",buffer);
  board->set("g1_escape_allowed",true);board->set("g1_escape_tried",unsigned(0));
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="odom";goal.pose.position.x=3.;goal.pose.position.y=2.;goal.pose.orientation.w=1.;
  board->set("goal",goal);
  BT::BehaviorTreeFactory factory;factory.registerFromPlugin(G1BT_PLUGIN_PATH);
  auto tree=factory.createTreeFromText(
      "<root main_tree_to_execute='Test'><BehaviorTree ID='Test'><G1CanEscape dx='{dx}' dy='{dy}'/></BehaviorTree></root>",board);
  auto result=BT::NodeStatus::RUNNING;
  const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(5);
  while(result==BT::NodeStatus::RUNNING&&std::chrono::steady_clock::now()<end) {
    result=tree.tickRoot();std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(result,BT::NodeStatus::SUCCESS);
  EXPECT_EQ(raw_calls.load(),7);
  EXPECT_GE(map_calls.load(),2);
  EXPECT_TRUE(board->get<bool>("g1_escape_used"));
  tree.haltTree();
}

TEST(RecoverySelection, SupervisorRetriesBeforeEscapeAndResetsEvidenceOnActualProgress) {
  if(!rclcpp::ok())rclcpp::init(0,nullptr);
  auto fixture=std::make_shared<rclcpp::Node>("supervisor_fixture");
  auto node=std::make_shared<rclcpp::Node>("supervisor_bt",rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("recovery_footprint","[[0.175,0.3],[0.175,-0.3],[-0.175,-0.3],[-0.175,0.3]]"),
      rclcpp::Parameter("escape_body_footprint","[[0.1,0.225],[0.1,-0.225],[-0.1,-0.225],[-0.1,0.225]]")}));
  auto buffer=std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf2_ros::TransformListener listener(*buffer);tf2_ros::TransformBroadcaster broadcaster(fixture);
  auto maps=fixture->create_publisher<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local());
  auto states=fixture->create_publisher<std_msgs::msg::String>("/g1_cmd_status",2);
  const auto began=std::chrono::steady_clock::now();
  const auto elapsed=[&]{return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();};
  auto timer=fixture->create_wall_timer(std::chrono::milliseconds(25),[&] {
    geometry_msgs::msg::TransformStamped t;t.header.stamp=fixture->now();t.header.frame_id="map";t.child_frame_id="odom";t.transform.rotation.w=1.;
    broadcaster.sendTransform(t);t.header.frame_id="odom";t.child_frame_id="base_footprint";
    t.transform.translation.x=elapsed()<3.?2.:2.04;t.transform.translation.y=2.;broadcaster.sendTransform(t);
    std_msgs::msg::String state;state.data=R"({"blocked":[],"sdk_return_code":0,"measured_velocity":[0,0,0]})";states->publish(state);
  });
  nav_msgs::msg::OccupancyGrid map;map.header.frame_id="map";map.info.width=map.info.height=100;
  map.info.resolution=.05;map.info.origin.orientation.w=1.;map.data.assign(10000,0);maps->publish(map);
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(fixture);
  std::thread spin([&]{executor.spin();});
  struct Cleanup {
    rclcpp::executors::SingleThreadedExecutor& executor;std::thread& thread;
    ~Cleanup(){executor.cancel();if(thread.joinable())thread.join();}
  } cleanup{executor,spin};
  auto board=BT::Blackboard::create();board->set("node",node);board->set("tf_buffer",buffer);
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="map";goal.pose.position.x=3.;goal.pose.position.y=2.;goal.pose.orientation.w=1.;board->set("goal",goal);
  int failures=0,escapes=0;
  BT::BehaviorTreeFactory factory;factory.registerFromPlugin(G1BT_PLUGIN_PATH);
  factory.registerSimpleAction("FailedController",[&](BT::TreeNode&){++failures;return BT::NodeStatus::FAILURE;});
  factory.registerSimpleAction("EscapeAttempt",[&](BT::TreeNode&){++escapes;return BT::NodeStatus::SUCCESS;});
  auto tree=factory.createTreeFromText("<root main_tree_to_execute='Test'><BehaviorTree ID='Test'><G1NavigationSupervisor><FailedController/><EscapeAttempt/></G1NavigationSupervisor></BehaviorTree></root>",board);
  while(elapsed()<10.8&&escapes==0) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
    // The movement at 3 s is genuine progress. Even repeated failures must
    // not authorize recovery until a new full progress window has elapsed.
    if(elapsed()<8.9){EXPECT_EQ(escapes,0);}
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_GE(failures,2);EXPECT_EQ(escapes,1);tree.haltTree();
  // The real run attempted a 20 cm escape with only 8 cm left to the goal.
  // A new nearby target must keep retrying final-pose control, even after a
  // full no-progress window; it must not invoke the translation subtree.
  goal.pose.position.x=2.12;board->set("goal",goal);
  const double near_started=elapsed();
  while(elapsed()-near_started<8.) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
    EXPECT_EQ(escapes,1);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  tree.haltTree();
}
