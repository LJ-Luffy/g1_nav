#include <gtest/gtest.h>
#include <rcl/time.h>
#include <thread>
#include <pluginlib/class_loader.hpp>
#include "../src/g1_motion_critic.cpp"

class MotionContinuity : public testing::Test {
 protected:
  static void SetUpTestSuite() {rclcpp::init(0,nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override {
    node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("motion_continuity_test");
    ASSERT_EQ(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()),RCL_RET_OK);
    at(100.);
    map=std::make_shared<nav2_costmap_2d::Costmap2DROS>("continuity_costmap");
    map->set_parameter(rclcpp::Parameter("plugins",std::vector<std::string>{"inflation_layer"}));
    map->declare_parameter("inflation_layer.plugin",std::string("nav2_costmap_2d::InflationLayer"));
    map->configure();
    parameters=std::make_unique<mppi::ParametersHandler>(node);
    node->declare_parameter("FollowPath.G1MotionCritic.lateral_cost_weight",10.);
    critic=std::make_unique<mppi::critics::G1MotionCritic>();
    critic->on_configure(node,"FollowPath","FollowPath.G1MotionCritic",map,parameters.get());
    publisher=node->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel_safe",1);
    publisher->on_activate();executor.add_node(node->get_node_base_interface());
  }
  void TearDown() override {
    executor.remove_node(node->get_node_base_interface());critic.reset();parameters.reset();map->cleanup();
  }
  void at(double seconds) {
    ASSERT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(),
        int64_t(seconds*1e9)),RCL_RET_OK);
  }
  void approved(double value,const std::string& frame="base_footprint") {
    geometry_msgs::msg::TwistStamped msg;msg.header.stamp=node->now();msg.header.frame_id=frame;
    msg.twist.linear.y=value;
    for(int i=0;i<20;++i){publisher->publish(msg);executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(5));}
  }
  std::array<float,2> score() {
    mppi::models::State state;state.reset(2,2);state.pose.pose.orientation.w=1.;
    state.vy(0,0)=state.vy(1,0)=.2f; // Measured gait drift conflicts with approved direction.
    state.vy(0,1)=.2f;state.vy(1,1)=-.2f;
    mppi::models::Trajectories trajectories;trajectories.reset(2,2);
    mppi::models::Path path;path.reset(1);path.x(0)=.1f;
    xt::xtensor<float,1> costs=xt::zeros<float>({2});float dt=.1f;
    mppi::CriticData data{state,trajectories,path,costs,dt,false,nullptr,nullptr,std::nullopt,std::nullopt};
    critic->score(data);return {costs(0),costs(1)};
  }
  float sideCost(float goal_distance,bool near_wall,double wall_x=.25) {
    auto* grid=map->getCostmap();grid->resizeMap(120,120,.05,-3.,-3.);
    if(near_wall){unsigned mx,my;grid->worldToMap(wall_x,0.,mx,my);grid->setCost(mx,my,254);}
    mppi::models::State state;state.reset(2,2);state.pose.pose.orientation.w=1.;
    state.vx.fill(.25f);state.vy(1,0)=state.vy(1,1)=.2f;
    mppi::models::Trajectories trajectories;trajectories.reset(2,2);
    mppi::models::Path path;path.reset(4);
    for(size_t i=0;i<4;++i)path.x(i)=goal_distance*i/3.f;
    xt::xtensor<float,1> costs=xt::zeros<float>({2});float dt=.1f;
    mppi::CriticData data{state,trajectories,path,costs,dt,false,nullptr,nullptr,std::nullopt,std::nullopt};
    critic->score(data);return costs(1)-costs(0);
  }
  std::array<float,2> lateralTimingCost(float goal_distance) {
    auto* grid=map->getCostmap();grid->resizeMap(120,120,.05,-3.,-3.);
    mppi::models::State state;state.reset(2,35);state.pose.pose.orientation.w=1.;
    state.vx.fill(.25f);
    for(size_t step=1;step<35;++step)state.vy(step<=17?0:1,step)=.2f;
    mppi::models::Trajectories trajectories;trajectories.reset(2,35);
    mppi::models::Path path;path.reset(4);
    for(size_t i=0;i<4;++i)path.x(i)=goal_distance*i/3.f;
    xt::xtensor<float,1> costs=xt::zeros<float>({2});float dt=.1f;
    mppi::CriticData data{state,trajectories,path,costs,dt,false,nullptr,nullptr,std::nullopt,std::nullopt};
    critic->score(data);return {costs(0),costs(1)};
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map;
  std::unique_ptr<mppi::ParametersHandler> parameters;
  std::unique_ptr<mppi::critics::G1MotionCritic> critic;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher;
  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(MotionContinuity, FreshApprovedDirectionOutranksOppositeGaitDrift) {
  const auto before=score();EXPECT_LT(before[0],before[1]);
  approved(-.2);const auto after=score();EXPECT_GT(after[0],after[1]);
}
TEST_F(MotionContinuity, ExpiredOrInvalidFeedbackFallsBackToMeasuredMotion) {
  approved(-.2);at(100.201);auto costs=score();EXPECT_LT(costs[0],costs[1]);
  at(101.);approved(-.2);costs=score();EXPECT_GT(costs[0],costs[1]);
  approved(-.2,"wrong_frame");costs=score();EXPECT_LT(costs[0],costs[1]);
}
TEST_F(MotionContinuity, AStopDoesNotRetainTheOldDirectionalPreference) {
  approved(-.2);approved(0.);const auto costs=score();EXPECT_NEAR(costs[0],costs[1],1e-5f);
}

TEST_F(MotionContinuity, SlowCornerAlreadyScoresTheRouteBeforeSixtyCentimetresOfPrediction) {
  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader("nav2_mppi_controller","mppi::critics::CriticFunction");
  auto align=loader.createSharedInstance("mppi::critics::PathAlignCritic");
  node->declare_parameter("FollowPath.PathAlignCritic.offset_from_furthest",2);
  node->declare_parameter("FollowPath.PathAlignCritic.trajectory_point_step",2);
  align->on_configure(node,"FollowPath","FollowPath.PathAlignCritic",map,parameters.get());
  mppi::models::State state;state.reset(2,10);state.pose.pose.orientation.w=1.;
  mppi::models::Trajectories trajectories;trajectories.reset(2,10);
  mppi::models::Path path;path.reset(25);
  for(size_t i=0;i<25;++i){path.x(i)=.05f*std::min(i,size_t(3));path.y(i)=.05f*std::max(0,int(i)-3);}
  for(size_t i=0;i<10;++i) {
    const float progress=.025f*i;
    trajectories.x(0,i)=std::min(.15f,progress);trajectories.y(0,i)=std::max(0.f,progress-.15f);
    trajectories.x(1,i)=progress*.7071f;trajectories.y(1,i)=progress*.7071f;
  }
  xt::xtensor<float,1> costs=xt::zeros<float>({2});float dt=.1f;
  mppi::CriticData data{state,trajectories,path,costs,dt,false,nullptr,nullptr,std::vector<bool>(25,true),size_t(5)};
  align->score(data);
  EXPECT_GT(costs(1),costs(0)+.15f);
  // A blocked local path must still permit a detour, rather than forcing
  // the robot to track an obstacle that appeared on the old route.
  costs.fill(0.f);data.path_pts_valid=std::vector<bool>(25,false);align->score(data);
  EXPECT_NEAR(costs(0),costs(1),1e-6f);
}
TEST_F(MotionContinuity, NearCabinetRelaxesExtraLateralPreferenceAndGoalCanSideStep) {
  const float clear=sideCost(2.f,false),near=sideCost(2.f,true),at_margin=sideCost(2.f,true,.05);
  EXPECT_NEAR(clear,.2f,1e-5f);
  EXPECT_GT(near,0.f);EXPECT_LT(near,.5f*clear);
  EXPECT_NEAR(at_margin,0.f,1e-5f);
  EXPECT_NEAR(sideCost(.4f,true),0.f,1e-5f);
}
TEST_F(MotionContinuity, DoNotKeepDeferringForwardAlignmentToTheEndOfEveryPrediction) {
  const auto transit=lateralTimingCost(2.f),terminal=lateralTimingCost(.4f);
  // Equal integrated sideways distances. Subtract the identical continuity
  // costs measured inside the goal region, where lateral preference fades.
  const float crab_now=transit[0]-terminal[0],crab_later=transit[1]-terminal[1];
  EXPECT_GT(crab_now,3.f*crab_later);EXPECT_GT(crab_later,0.f);
}

TEST(ObstacleMotion, StationsDoNotMoveAndCrossingHasAConsistentLead) {
  using Tracker=g1_navigation::ObstacleMotion;
  Tracker tracker;
  std::vector<Tracker::XY> points;
  float y=-.55f;
  std::vector<g1_navigation::MovingObstacle> moving;
  for (int frame=0;frame<7;++frame) {
    points.clear();
    for (int i=0;i<4;++i) for (int j=0;j<4;++j) {
      points.push_back({1.f+.075f*i,y+.075f*j});
      points.push_back({-.8f+.075f*i,.7f+.075f*j});
    }
    moving=tracker.update(10.+frame*.1,{0.f,0.f},points);
    if(frame<2){
      EXPECT_TRUE(moving.empty());
    }
    y+=.055f;
  }
  ASSERT_EQ(moving.size(),1u);
  EXPECT_NEAR(moving[0].vx,0.f,.01f);
  EXPECT_GT(moving[0].vy,.28f);
  const float future_y=moving[0].y+moving[0].vy*.8f;
  EXPECT_GT(g1_navigation::movingClearanceCost(.95f,future_y,moving[0].x,future_y,.36f),
            g1_navigation::movingClearanceCost(.95f,-.55f,moving[0].x,future_y,.36f));
  EXPECT_TRUE(tracker.update(11.,{0.f,0.f},points).empty());
}
