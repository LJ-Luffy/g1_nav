#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <thread>
#include <fstream>
#include <limits>
#include <sstream>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/utils/shared_library.h>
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
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nlohmann/json.hpp>
#include "../src/escape_attempts.hpp"

class ScriptedTrack : public BT::ActionNodeBase {
 public:
  ScriptedTrack(const std::string& name,const BT::NodeConfiguration& config,
                std::function<BT::NodeStatus()> run):BT::ActionNodeBase(name,config),run_(std::move(run)){}
  static BT::PortsList providedPorts(){return {};}
  BT::NodeStatus tick() override{return run_();}
  void halt() override{setStatus(BT::NodeStatus::IDLE);}
 private:
  std::function<BT::NodeStatus()> run_;
};

TEST(RecoverySelection, PeriodicReplanningUpdatesAValidDetourWhenTheShortcutReopens) {
  if(!rclcpp::ok())rclcpp::init(0,nullptr);
  for(const auto* name:{"navigate.xml","navigate_through_poses.xml"}) {
    std::ifstream file(std::string(G1_BT_DIR)+"/"+name);std::ostringstream text;text<<file.rdbuf();
    const auto xml=text.str();const auto first=xml.find("<Fallback>"),end=xml.find("</Fallback>",first);
    ASSERT_NE(first,std::string::npos);ASSERT_NE(end,std::string::npos);
    auto board=BT::Blackboard::create();board->set("g1_route_found",true);
    auto node=std::make_shared<rclcpp::Node>("checked_route_fixture");
    auto buffer=std::make_shared<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped robot;
    robot.header.stamp=node->now();robot.header.frame_id="route_test_map";
    robot.child_frame_id="base_footprint";robot.transform.translation.x=.5;robot.transform.rotation.w=1.;
    ASSERT_TRUE(buffer->setTransform(robot,"test",true));
    board->set("node",node);board->set("tf_buffer",buffer);
    geometry_msgs::msg::PoseStamped goal;board->set("goal",goal);board->set("g1_final_goal",goal);
    board->set("remaining_goals",std::vector<geometry_msgs::msg::PoseStamped>{goal});
    nav_msgs::msg::Path path;path.poses.resize(4);
    path.poses[1].pose.position.y=3.;path.poses[2].pose.position.x=4.;path.poses[2].pose.position.y=3.;
    path.poses.back().pose.position.x=4.;board->set("path",path);
    bool valid=true,plan_ok=true;unsigned plans=0,validations=0;
    double obstacle_x=std::numeric_limits<double>::infinity();
    BT::BehaviorTreeFactory factory;
    factory.registerFromPlugin(G1BT_PLUGIN_PATH);
    factory.registerFromPlugin(BT::SharedLibrary::getOSName("nav2_truncate_path_local_action_bt_node"));
    factory.registerSimpleAction("TruncatePath",[](BT::TreeNode& n){
      nav_msgs::msg::Path path;n.getInput("input_path",path);n.setOutput("output_path",path);return BT::NodeStatus::SUCCESS;
    },{BT::InputPort<double>("distance"),BT::InputPort<nav_msgs::msg::Path>("input_path"),BT::OutputPort<nav_msgs::msg::Path>("output_path")});
    factory.registerSimpleCondition("IsPathValid",[&](BT::TreeNode& n){
      ++validations;
      nav_msgs::msg::Path path;n.getInput("path",path);
      const bool clear=std::none_of(path.poses.begin(),path.poses.end(),[&](const auto& pose){
        return pose.pose.position.x>=obstacle_x;
      });
      return valid&&clear&&!path.poses.empty()?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
    },{BT::InputPort<nav_msgs::msg::Path>("path")});
    for(const auto* compute:{"ComputePathToPose","ComputePathThroughPoses"})factory.registerSimpleAction(compute,[&](BT::TreeNode& n){
      ++plans;
      nav_msgs::msg::Path next;
      if(plan_ok){next.poses.resize(2);next.poses.back().pose.position.x=4.;}
      // Nav2 clears a failed action's output; it must only clear the candidate.
      n.setOutput("path",next);return plan_ok?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
    },{BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals"),
       BT::OutputPort<nav_msgs::msg::Path>("path"),BT::InputPort<std::string>("planner_id")});
    factory.registerSimpleCondition("GoalReached",[](BT::TreeNode&){return BT::NodeStatus::FAILURE;},
        {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),BT::InputPort<std::string>("global_frame"),BT::InputPort<std::string>("robot_base_frame")});
    auto tree=factory.createTreeFromText("<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>"+
        xml.substr(first,end-first+11)+"</BehaviorTree></root>",board);
    for(int i=0;i<5;++i)EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);
    EXPECT_EQ(plans,5u);EXPECT_EQ(validations,0u);
    // The old 10 m detour was still valid, but each new 4 m plan is adopted.
    ASSERT_EQ(board->get<nav_msgs::msg::Path>("path").poses.size(),2u);
    EXPECT_DOUBLE_EQ(board->get<nav_msgs::msg::Path>("path").poses.back().pose.position.x,4.);
    plan_ok=false;EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);
    EXPECT_EQ(plans,6u);EXPECT_EQ(validations,1u);
    EXPECT_EQ(board->get<nav_msgs::msg::Path>("path").poses.size(),2u);
    EXPECT_TRUE(board->get<nav_msgs::msg::Path>("candidate_path").poses.empty());
    valid=false;EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);EXPECT_EQ(plans,7u);
    board->set("path",nav_msgs::msg::Path());board->set("g1_route_found",false);valid=true;
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE); // A new task cannot reuse the old goal's path.
    plan_ok=true;EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);EXPECT_EQ(plans,9u);

    nav_msgs::msg::Path tracked;
    tracked.header.frame_id=robot.header.frame_id;
    for(int i=0;i<=16;++i){
      geometry_msgs::msg::PoseStamped pose;pose.header=tracked.header;
      pose.pose.position.x=.25*i;pose.pose.orientation.w=1.;tracked.poses.push_back(pose);
    }
    board->set("path",tracked);board->set("g1_route_found",true);plan_ok=false;
    obstacle_x=3.;
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);
    const auto local=board->get<nav_msgs::msg::Path>("local_validation_path");
    ASSERT_FALSE(local.poses.empty());
    EXPECT_DOUBLE_EQ(local.poses.front().pose.position.x,.5);
    EXPECT_GE(local.poses.back().pose.position.x,1.75);
    EXPECT_LT(local.poses.back().pose.position.x,obstacle_x);
    EXPECT_EQ(board->get<nav_msgs::msg::Path>("path"),tracked); // FollowPath still gets the real endpoint.
    obstacle_x=1.;
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);
    tracked.header.stamp=node->now();
    board->set("path",tracked);
    const auto before=validations;
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);
    EXPECT_EQ(validations,before); // A recent failure leaves the live controller to avoid the obstacle.
    EXPECT_EQ(board->get<nav_msgs::msg::Path>("path"),tracked);
    tracked.header.stamp=node->now()-rclcpp::Duration::from_seconds(3.1);
    board->set("path",tracked);
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE); // The same blocked path cannot be kept indefinitely.
    obstacle_x=3.;board->set("g1_route_found",false);
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);
    board->set("g1_route_found",true);board->set("path",nav_msgs::msg::Path());
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE); // The previous prefix cannot rescue an empty route.
  }
}

TEST(RecoverySelection, PlannerFailureKeepsTrackedFinalApproachButCannotDeclareArrival) {
  for(const auto* name:{"navigate.xml","navigate_through_poses.xml"}) {
    std::ifstream file(std::string(G1_BT_DIR)+"/"+name);std::ostringstream buffer;buffer<<file.rdbuf();
    const auto xml=buffer.str(),tag=std::string("<Sequence name=\"FinishExistingApproach\">");
    const auto first=xml.find(tag);ASSERT_NE(first,std::string::npos);
    const auto end=xml.find("</Sequence>",first);ASSERT_NE(end,std::string::npos);
    auto board=BT::Blackboard::create();board->set("g1_route_found",false);
    board->set("g1_final_goal",geometry_msgs::msg::PoseStamped());
    bool inside=true;int follows=0;BT::NodeStatus control=BT::NodeStatus::RUNNING;
    BT::BehaviorTreeFactory factory;
    factory.registerSimpleCondition("GoalReached",[&](BT::TreeNode&) {
      return inside?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
    },{BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
       BT::InputPort<std::string>("global_frame"),BT::InputPort<std::string>("robot_base_frame")});
    factory.registerBuilder<ScriptedTrack>("Track",[&](const std::string& name,const BT::NodeConfiguration& config) {
      return std::make_unique<ScriptedTrack>(name,config,[&](){++follows;return control;});
    });
    auto tree=factory.createTreeFromText("<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>"
        "<Sequence><Fallback><AlwaysFailure/>"+xml.substr(first,end-first+11)+
        "</Fallback><Track/></Sequence></BehaviorTree></root>",board);
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);EXPECT_EQ(follows,0);
    board->set("g1_route_found",true);inside=false;
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);EXPECT_EQ(follows,0);
    inside=true;EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);EXPECT_EQ(follows,1);
    control=BT::NodeStatus::FAILURE;
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE); // Local control still owns collision failures.
    control=BT::NodeStatus::SUCCESS;
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS); // Only FollowPath can complete the task.
  }
}

TEST(RecoverySelection, NoRouteYetMustProveExitConnectsToGoalBeforeMoving) {
  for(const auto* name:{"navigate.xml","navigate_through_poses.xml"}) {
    std::ifstream file(std::string(G1_BT_DIR)+"/"+name);std::ostringstream buffer;buffer<<file.rdbuf();
    const auto xml=buffer.str();const auto first=xml.find("<Sequence name=\"OneCheckedEscape\">");
    ASSERT_NE(first,std::string::npos);const auto end=xml.find("</Sequence>",first);
    auto board=BT::Blackboard::create();bool reachable=false;int probes=0,moves=0;
    board->set("g1_route_found",false);
    board->set("g1_escape_route_goal",geometry_msgs::msg::PoseStamped());
    BT::BehaviorTreeFactory factory;
    factory.registerSimpleAction("G1CanEscape",[](BT::TreeNode& node){
      node.setOutput("start",geometry_msgs::msg::PoseStamped());return BT::NodeStatus::SUCCESS;
    },{BT::OutputPort<double>("dx"),BT::OutputPort<double>("dy"),BT::OutputPort<geometry_msgs::msg::PoseStamped>("start")});
    factory.registerSimpleAction("ComputePathToPose",[&](BT::TreeNode&){++probes;return reachable?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;},
        {BT::InputPort<geometry_msgs::msg::PoseStamped>("start"),BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
         BT::OutputPort<nav_msgs::msg::Path>("path"),BT::InputPort<std::string>("planner_id")});
    factory.registerSimpleAction("G1Escape",[&](BT::TreeNode&){++moves;return BT::NodeStatus::SUCCESS;},
        {BT::InputPort<geometry_msgs::msg::PoseStamped>("target"),BT::InputPort<int>("server_timeout")});
    auto tree=factory.createTreeFromText("<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>"+
        xml.substr(first,end-first+11)+"</BehaviorTree></root>",board);
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);EXPECT_EQ(probes,1);EXPECT_EQ(moves,0);
    reachable=true;EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);EXPECT_EQ(probes,2);EXPECT_EQ(moves,1);
    // An already tracked route retains normal recovery if a person now blocks replanning.
    reachable=false;board->set("g1_route_found",true);
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);EXPECT_EQ(probes,2);EXPECT_EQ(moves,2);
  }
}

TEST(RecoveryAction, CorrelatesFailureCauseWithGoalAndCountsEachResultOnlyOnce) {
  using Action=nav2_msgs::action::BackUp;
  using Handle=rclcpp_action::ServerGoalHandle<Action>;
  using Budget=g1_navigation::recovery::EscapeAttempts;
  if(!rclcpp::ok())rclcpp::init(0,nullptr);
  auto fixture=std::make_shared<rclcpp::Node>("escape_outcome_fixture");
  auto node=std::make_shared<rclcpp::Node>("escape_outcome_bt");
  auto outcomes=fixture->create_publisher<std_msgs::msg::String>("/g1_navigation/escape_status",
      rclcpp::QoS(16).reliable().transient_local());
  std::vector<std::thread> workers;std::atomic<unsigned> calls{0};
  auto server=rclcpp_action::create_server<Action>(fixture,"escape",
      [](const rclcpp_action::GoalUUID&,std::shared_ptr<const Action::Goal>){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](std::shared_ptr<Handle>){return rclcpp_action::CancelResponse::ACCEPT;},
      [&](std::shared_ptr<Handle> goal) {
        // The checked endpoint survives asynchronous action startup. These
        // map-sized coordinates must never be interpreted as a body offset.
        EXPECT_DOUBLE_EQ(goal->get_goal()->target.x,2.2);
        EXPECT_DOUBLE_EQ(goal->get_goal()->target.y,-1.4);
        const unsigned call=++calls;
        workers.emplace_back([&,goal,call] {
          if(call==4) {
            for(int i=0;i<400;++i) {
              if(goal->is_canceling()){goal->canceled(std::make_shared<Action::Result>());return;}
              goal->publish_feedback(std::make_shared<Action::Feedback>());
              std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            goal->abort(std::make_shared<Action::Result>());return;
          }
          // Give discovery and status delivery time before the Action result.
          std::this_thread::sleep_for(std::chrono::milliseconds(60));
          std_msgs::msg::String status;
          const std::string id=call==3?std::string(32,'f'):g1_navigation::recovery::escapeGoalId(goal->get_goal_id());
          status.data=nlohmann::json{{"goal_id",id},{"retryable",call==1},
              {"reason",call==1?"脱困里程计位姿无效":"脱困2秒未向出口接近1厘米"}}.dump();
          outcomes->publish(status);
          std::this_thread::sleep_for(std::chrono::milliseconds(40));
          goal->abort(std::make_shared<Action::Result>());
        });
      });
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(fixture);
  std::thread spin([&]{executor.spin();});
  struct Cleanup {
    rclcpp::executors::SingleThreadedExecutor& executor;std::thread& spin;std::vector<std::thread>& workers;
    ~Cleanup(){executor.cancel();if(spin.joinable())spin.join();for(auto& w:workers)if(w.joinable())w.join();}
  } cleanup{executor,spin,workers};
  auto board=BT::Blackboard::create();board->set("node",node);
  board->set("bt_loop_duration",std::chrono::milliseconds(10));
  board->set("server_timeout",std::chrono::milliseconds(500));
  board->set("wait_for_service_timeout",std::chrono::milliseconds(2000));
  board->set("number_recoveries",0);
  auto budget=std::make_shared<Budget>();board->set("g1_escape_attempts",budget);
  geometry_msgs::msg::PoseStamped exit;exit.header.frame_id="odom";
  exit.pose.position.x=2.2;exit.pose.position.y=-1.4;exit.pose.orientation.w=1.;
  board->set("checked_exit",exit);
  BT::BehaviorTreeFactory factory;factory.registerFromPlugin(G1BT_PLUGIN_PATH);
  auto tree=factory.createTreeFromText(
      "<root main_tree_to_execute='Test'><BehaviorTree ID='Test'><G1Escape target='{checked_exit}'/></BehaviorTree></root>",board);
  for(unsigned call=1;call<=3;++call) {
    const unsigned sector=call==3?1:2;board->set("g1_escape_sector",sector);
    auto result=BT::NodeStatus::RUNNING;
    const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(result==BT::NodeStatus::RUNNING&&std::chrono::steady_clock::now()<end) {
      result=tree.tickRoot();std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_EQ(result,BT::NodeStatus::FAILURE);
    if(call==1){EXPECT_EQ(budget->spent,0u);EXPECT_EQ(budget->transient[2],1u);}
    if(call==2){EXPECT_EQ(budget->spent,4u);EXPECT_EQ(budget->transient[2],1u);}
    if(call==3){EXPECT_EQ(budget->spent,4u);EXPECT_EQ(budget->transient[1],1u);}
    tree.haltTree(); // Must not count the same aborted result a second time.
  }
  // A fourth Action cannot be sent just because the preceding result was
  // retryable or a short exit completed. Only genuine navigation progress
  // (represented by a new supervisor budget) restores permission.
  board->set("g1_escape_sector",unsigned(0));
  EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);
  EXPECT_EQ(calls.load(),3u);EXPECT_EQ(budget->started,3u);
  EXPECT_EQ(board->get<int>("number_recoveries"),3);
  tree.haltTree();
  budget=std::make_shared<Budget>();board->set("g1_escape_attempts",budget);
  board->set("g1_escape_sector",unsigned(0));
  board->set("g1_escape_commanded",false);
  const auto cancel_end=std::chrono::steady_clock::now()+std::chrono::seconds(2);
  while(!board->get<bool>("g1_escape_commanded")&&std::chrono::steady_clock::now()<cancel_end) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(board->get<bool>("g1_escape_commanded"));
  board->set("g1_escape_protected_stop",true);tree.haltTree();
  EXPECT_EQ(budget->spent,0u);EXPECT_EQ(budget->transient[0],1u);
  EXPECT_EQ(calls.load(),4u);EXPECT_EQ(budget->started,1u);
}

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
  board->set("g1_escape_allowed",true);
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
  EXPECT_EQ(board->get<std::shared_ptr<g1_navigation::recovery::EscapeAttempts>>("g1_escape_attempts")->exhausted(),0u);
  const auto first_sector=board->get<unsigned>("g1_escape_sector");
  const auto budget=board->get<std::shared_ptr<g1_navigation::recovery::EscapeAttempts>>("g1_escape_attempts");
  // Expired cooldown must not send us straight back into the same failing exit.
  budget->finish(first_sector,true,0.);
  tree.haltTree();result=BT::NodeStatus::RUNNING;
  const auto retry_end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
  while(result==BT::NodeStatus::RUNNING&&std::chrono::steady_clock::now()<retry_end) {
    result=tree.tickRoot();std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(result,BT::NodeStatus::SUCCESS);
  EXPECT_NE(board->get<unsigned>("g1_escape_sector"),first_sector);
  EXPECT_EQ(budget->exhausted(),0u);
  tree.haltTree();
}

TEST(RecoverySelection, FinalClosingMayProgressButOscillationMustEndWithoutAnEscape) {
  if(!rclcpp::ok())rclcpp::init(0,nullptr);
  auto fixture=std::make_shared<rclcpp::Node>("terminal_progress_fixture");
  auto node=std::make_shared<rclcpp::Node>("terminal_progress_bt",rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("recovery_footprint","[[0.16,0.285],[0.16,-0.285],[-0.16,-0.285],[-0.16,0.285]]"),
      rclcpp::Parameter("recovery_progress_timeout",.25)}));
  auto buffer=std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf2_ros::TransformListener listener(*buffer);tf2_ros::TransformBroadcaster broadcaster(fixture);
  auto maps=fixture->create_publisher<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local());
  auto states=fixture->create_publisher<std_msgs::msg::String>("/g1_cmd_status",2);
  const auto began=std::chrono::steady_clock::now();
  const auto elapsed=[&]{return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();};
  auto timer=fixture->create_wall_timer(std::chrono::milliseconds(20),[&] {
    geometry_msgs::msg::TransformStamped t;t.header.stamp=fixture->now();t.header.frame_id="map";t.child_frame_id="odom";t.transform.rotation.w=1.;
    broadcaster.sendTransform(t);t.header.frame_id="odom";t.child_frame_id="base_footprint";
    const double seconds=elapsed();
    t.transform.translation.x=2.+(seconds<1.2?.14-.06*seconds:.06+.008*std::sin(30*seconds));
    t.transform.translation.y=2.;broadcaster.sendTransform(t);
    std_msgs::msg::String s;s.data=R"({"blocked":[],"sdk_return_code":0,"measured_velocity":[0.05,0,0]})";states->publish(s);
  });
  nav_msgs::msg::OccupancyGrid map;map.header.frame_id="map";map.info.width=map.info.height=100;
  map.info.resolution=.05;map.info.origin.orientation.w=1.;map.data.assign(10000,0);maps->publish(map);
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(fixture);
  std::thread spin([&]{executor.spin();});
  struct Cleanup {rclcpp::executors::SingleThreadedExecutor& ex;std::thread& thread;
    ~Cleanup(){ex.cancel();if(thread.joinable())thread.join();}} cleanup{executor,spin};
  auto board=BT::Blackboard::create();board->set("node",node);board->set("tf_buffer",buffer);
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="map";goal.pose.position.x=goal.pose.position.y=2.;goal.pose.orientation.w=1.;board->set("goal",goal);
  unsigned escapes=0;BT::BehaviorTreeFactory factory;factory.registerFromPlugin(G1BT_PLUGIN_PATH);
  factory.registerBuilder<ScriptedTrack>("Track",[](const std::string& name,const BT::NodeConfiguration& cfg) {
    return std::make_unique<ScriptedTrack>(name,cfg,[](){return BT::NodeStatus::RUNNING;});
  });
  factory.registerSimpleAction("EscapeAttempt",[&](BT::TreeNode&){++escapes;return BT::NodeStatus::SUCCESS;});
  auto tree=factory.createTreeFromText("<root main_tree_to_execute='Test'><BehaviorTree ID='Test'><G1NavigationSupervisor><Track/><EscapeAttempt/></G1NavigationSupervisor></BehaviorTree></root>",board);
  auto result=BT::NodeStatus::RUNNING;
  while(elapsed()<3.&&result==BT::NodeStatus::RUNNING) {
    result=tree.tickRoot();if(elapsed()<1.2){EXPECT_EQ(result,BT::NodeStatus::RUNNING);}
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(result,BT::NodeStatus::FAILURE);EXPECT_EQ(escapes,0u);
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
  std::atomic_bool moving_after_escape{false},guard_hit{false};
  const auto began=std::chrono::steady_clock::now();
  const auto elapsed=[&]{return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();};
  auto timer=fixture->create_wall_timer(std::chrono::milliseconds(25),[&] {
    geometry_msgs::msg::TransformStamped t;t.header.stamp=fixture->now();t.header.frame_id="map";t.child_frame_id="odom";t.transform.rotation.w=1.;
    broadcaster.sendTransform(t);t.header.frame_id="odom";t.child_frame_id="base_footprint";
    t.transform.translation.x=elapsed()<3.?2.:2.06;t.transform.translation.y=2.;broadcaster.sendTransform(t);
    std_msgs::msg::String state;
    state.data=nlohmann::json{{"blocked",guard_hit?
        std::vector<std::string>{"collision_stopping_distance"}:std::vector<std::string>{}},
        {"sdk_return_code",0},{"measured_velocity",{0.,moving_after_escape?.1:0.,0.}}}.dump();
    states->publish(state);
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
  bool tracking_route=false;
  BT::BehaviorTreeFactory factory;factory.registerFromPlugin(G1BT_PLUGIN_PATH);
  factory.registerBuilder<ScriptedTrack>("FailedController",[&](const std::string& name,const BT::NodeConfiguration& cfg) {
    return std::make_unique<ScriptedTrack>(name,cfg,[&] {
      if(tracking_route) {
        nav_msgs::msg::Path path;path.poses={goal};board->set("path",path);
        return BT::NodeStatus::RUNNING;
      }
      ++failures;return BT::NodeStatus::FAILURE;
    });
  });
  factory.registerSimpleAction("EscapeAttempt",[&](BT::TreeNode&){
    ++escapes;moving_after_escape=true;return BT::NodeStatus::SUCCESS;
  });
  auto tree=factory.createTreeFromText("<root main_tree_to_execute='Test'><BehaviorTree ID='Test'><G1NavigationSupervisor><FailedController/><EscapeAttempt/></G1NavigationSupervisor></BehaviorTree></root>",board);
  while(elapsed()<10.8&&escapes==0) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
    // The movement at 3 s is genuine progress. Even repeated failures must
    // not authorize recovery until a new full progress window has elapsed.
    if(elapsed()<8.9){EXPECT_EQ(escapes,0);}
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_GE(failures,2);EXPECT_EQ(escapes,1);
  const int before_resume=failures;
  const double escape_finished=elapsed();
  while(elapsed()-escape_finished<.3) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
    EXPECT_EQ(failures,before_resume);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  moving_after_escape=false;
  const double stopped_at=elapsed();
  while(elapsed()-stopped_at<.5&&failures==before_resume) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_GT(failures,before_resume); // Resume on new measured rest, not a fixed delay.
  tree.haltTree();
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
  // Like the recorded door run, a local failure immediately followed a
  // collision stop, although the start pose was clear in the static map.
  goal.pose.position.x=3.1;board->set("goal",goal);
  tracking_route=true;guard_hit=true;moving_after_escape=true;
  const double door_started=elapsed();
  while(elapsed()-door_started<.2) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(board->get<bool>("g1_route_found"));
  tracking_route=false;guard_hit=false;
  const double still_moving=elapsed();
  while(elapsed()-still_moving<.25) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);EXPECT_EQ(escapes,1);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  moving_after_escape=false;
  const double door_stopped=elapsed();
  while(elapsed()-door_stopped<.95&&escapes==1) {
    EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_EQ(escapes,2);
  tree.haltTree();
}
