#include <gtest/gtest.h>
#include <rcl/time.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <nav2_core/goal_checker.hpp>
#include <pluginlib/class_loader.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "../src/precision_control.hpp"

class PrecisionPlugin : public testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0,nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("precision_regression");
    node->declare_parameter("goal.xy_goal_tolerance",.05);
    node->declare_parameter("goal.yaw_goal_tolerance",.10);
    ASSERT_EQ(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()),RCL_RET_OK);
    checker=loader.createSharedInstance("g1_navigation::G1PrecisionGoalChecker");
    checker->initialize(node,"goal",nullptr);
  }
  void at(double seconds) {
    ASSERT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(),
        static_cast<int64_t>(seconds*1e9)),RCL_RET_OK);
  }
  void reference(double x=9.,double yaw=1.) {
    if (auto* c=dynamic_cast<g1_navigation::GoalReferenceConsumer*>(checker.get()))
      c->setGoalReference({"map",x,3.,yaw});
  }
  geometry_msgs::msg::Pose pose(double x,double y,double yaw=0.) {
    geometry_msgs::msg::Pose p;p.position.x=x;p.position.y=y;
    p.orientation=tf2::toMsg(tf2::Quaternion(0,0,std::sin(yaw/2),std::cos(yaw/2)));return p;
  }
  pluginlib::ClassLoader<nav2_core::GoalChecker> loader{"nav2_core","nav2_core::GoalChecker"};
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node;
  nav2_core::GoalChecker::Ptr checker;
  geometry_msgs::msg::Twist stopped;
};

TEST_F(PrecisionPlugin, MapCorrectionsAndFrequentReplansCannotStarveArrival) {
  bool reached=false;
  for(int i=0;i<=12;++i) {
    at(10.+i*.1);
    if(i%3==0) checker->reset(); // More frequent than the 0.8 s settle time.
    reference();
    // Same original goal, translated/rotated into odom on EVERY check.
    const auto goal=pose(100.+.002*i,200.-.003*i,.5+.001*i);
    const auto query=pose(goal.position.x+.02,goal.position.y-.01,.52+.001*i);
    const bool value=checker->isGoalReached(query,goal,stopped);
    if(i<8) { EXPECT_FALSE(value); }
    reached|=value;
  }
  EXPECT_TRUE(reached);
}
TEST_F(PrecisionPlugin, SmallNewGoalMustStartANewDwell) {
  const auto goal=pose(1.,2.);
  for(int i=0;i<8;++i) {
    at(10.+i*.1);reference();EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));
  }
  checker->reset();at(10.8);reference(9.02); // Less than the 5 cm tolerance.
  EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));
  for(int i=1;i<=9;++i) {
    at(10.8+i*.1);reference(9.02);
    const bool reached=checker->isGoalReached(goal,goal,stopped);
    if(i<8) { EXPECT_FALSE(reached); } else if(i==9) { EXPECT_TRUE(reached); }
  }
}
TEST_F(PrecisionPlugin, DriftOrActualMotionStillRestartsConfirmation) {
  const auto goal=pose(1.,2.);
  for(int i=0;i<8;++i) {at(10.+i*.1);reference();EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));}
  at(10.8);reference();EXPECT_FALSE(checker->isGoalReached(pose(1.051,2.),goal,stopped));
  geometry_msgs::msg::Twist moving;moving.angular.z=.04;
  at(10.9);reference();EXPECT_FALSE(checker->isGoalReached(goal,goal,moving));
  for(int i=0;i<=9;++i) {
    at(11.+i*.1);reference();const bool reached=checker->isGoalReached(goal,goal,stopped);
    if(i<8) { EXPECT_FALSE(reached); } else if(i==9) { EXPECT_TRUE(reached); }
  }
}
TEST_F(PrecisionPlugin, MissingControlChecksCannotCountAsStandstill) {
  const auto goal=pose(1.,2.);at(10.);reference();EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));
  at(11.);reference();EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));
  at(5.);reference();EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));
}
TEST_F(PrecisionPlugin, OrdinaryResetWithoutOriginalReferenceRemainsConservative) {
  const auto goal=pose(1.,2.);
  for(int i=0;i<8;++i) {at(10.+i*.1);EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));}
  checker->reset();at(10.8);EXPECT_FALSE(checker->isGoalReached(goal,goal,stopped));
}
TEST_F(PrecisionPlugin, CurrentControlErrorAndArrivalCannotUseDifferentMapCorrections) {
  auto* consumer=dynamic_cast<g1_navigation::GoalReferenceConsumer*>(checker.get());
  ASSERT_NE(consumer,nullptr);
  const auto query=pose(1.,2.),historical_goal=pose(1.20,2.);
  bool reached=false;
  for(int i=0;i<=10;++i) {
    at(10.+i*.1);if(i%3==0)checker->reset();reference();
    consumer->setGoalError(.042,.058); // Current pose: 4.2 cm, 3.3 degrees.
    reached|=checker->isGoalReached(query,historical_goal,stopped);
  }
  EXPECT_TRUE(reached);
  // A consumed observation must never be reused, even with unchanged poses.
  at(11.1);EXPECT_FALSE(checker->isGoalReached(query,historical_goal,stopped));
  at(11.2);reference();consumer->setGoalError(.071,0.);
  EXPECT_FALSE(checker->isGoalReached(query,query,stopped)); // Still 7.1 cm away.
  at(11.3);reference();consumer->setGoalError(std::numeric_limits<double>::quiet_NaN(),0.);
  EXPECT_FALSE(checker->isGoalReached(query,query,stopped));
}
