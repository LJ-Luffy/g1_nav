#include <array>
#include <memory>
#include <vector>
#include <rcl/time.h>
#include <gtest/gtest.h>

// Exercise the actual layer, including native Nav2 grid composition. No SDK,
// robot connections, command publishers or simulated motion are created.
#include "../src/g1_obstacle_layer.cpp"

namespace {
using Point = std::array<float, 4>;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::FREE_SPACE;

class ObstacleEvidence : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("obstacle_evidence_test");
    node->declare_parameter("track_unknown_space", false);
    node->declare_parameter("transform_tolerance", .3);
    for (const auto& name : {"confirmed", "baseline"}) {
      node->declare_parameter(std::string(name)+".min_obstacle_height", -10.);
      node->declare_parameter(std::string(name)+".max_obstacle_height", 10.);
    }
    clock = node->get_clock();
    ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
    at(100.);
    tf = std::make_unique<tf2_ros::Buffer>(clock);
    grid = std::make_unique<nav2_costmap_2d::LayeredCostmap>("odom", false, false);
    grid->resizeMap(240, 240, .05, -6., -6.);
    group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    confirmed = std::make_unique<g1_navigation::ConfirmedObstacleLayer>();
    baseline = std::make_unique<nav2_costmap_2d::ObstacleLayer>();
    confirmed->initialize(grid.get(), "confirmed", tf.get(), node, group);
    baseline->initialize(grid.get(), "baseline", tf.get(), node, group);
  }
  void at(double seconds) {
    ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(),
              static_cast<int64_t>(std::llround(seconds * 1e9))), RCL_RET_OK);
  }
  void nearFootprint() {
    std::vector<geometry_msgs::msg::Point> footprint(4);
    const double xs[4]={.16,.16,-.16,-.16},ys[4]={.285,-.285,-.285,.285};
    for(int i=0;i<4;++i){footprint[i].x=xs[i];footprint[i].y=ys[i];}
    grid->setFootprint(footprint);
  }
  nav2_costmap_2d::Observation observation(double time, const std::vector<Point>& points,
                                          bool only_obstacles=false) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "odom";
    cloud.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(time*1e9)));
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
        "y", 1, sensor_msgs::msg::PointField::FLOAT32,
        "z", 1, sensor_msgs::msg::PointField::FLOAT32,
        "obstacle", 1, sensor_msgs::msg::PointField::FLOAT32);
    std::vector<Point> selected;
    for (const auto& point : points) if (!only_obstacles || point[3] == 1.f) selected.push_back(point);
    modifier.resize(selected.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"), label(cloud, "obstacle");
    for (const auto& point : selected) {
      *x=point[0]; *y=point[1]; *z=point[2]; *label=point[3];
      ++x; ++y; ++z; ++label;
    }
    geometry_msgs::msg::Point origin; origin.z=1.3;
    return nav2_costmap_2d::Observation(origin, cloud, 8., .2, 10., 0.);
  }
  void frame(double time, const std::vector<Point>& points) {
    auto all = observation(time, points), marking = observation(time, points, true);
    confirmed->clearStaticObservations(true, true);
    baseline->clearStaticObservations(true, true);
    confirmed->addStaticObservation(all, false, true);
    baseline->addStaticObservation(all, false, true);
    baseline->addStaticObservation(marking, true, false);
    at(time); update();
  }
  void rayFrame(double time,const std::array<float,3>& ray_origin) {
    auto all=observation(time,{{1.f,0.f,.1f,0.f}});
    auto& cloud=*all.cloud_;sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2Fields(7,"x",1,7,"y",1,7,"z",1,7,"obstacle",1,7,
        "ray_odom_x",1,7,"ray_odom_y",1,7,"ray_odom_z",1,7);mod.resize(1);
    for(const auto& entry:std::vector<std::pair<std::string,float>>{
        {"x",1.f},{"y",0.f},{"z",.1f},{"obstacle",0.f},
        {"ray_odom_x",ray_origin[0]},{"ray_odom_y",ray_origin[1]},{"ray_odom_z",ray_origin[2]}}) {
      sensor_msgs::PointCloud2Iterator<float> value(cloud,entry.first);*value=entry.second;
    }
    confirmed->clearStaticObservations(true,true);confirmed->addStaticObservation(all,false,true);
    at(time);double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
    confirmed->updateBounds(0.,0.,0.,&x0,&y0,&x1,&y1);
  }
  void update() {
    for (auto* layer : {static_cast<nav2_costmap_2d::ObstacleLayer*>(confirmed.get()), baseline.get()}) {
      double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
      layer->updateBounds(0., 0., 0., &x0, &y0, &x1, &y1);
    }
  }
  unsigned char cost(nav2_costmap_2d::ObstacleLayer& layer, float x, float y) {
    // Query the measured FLOAT32 coordinate, not a neighbouring double-precision
    // cell at an exact 5 cm boundary (for example literal 0.1 vs float 0.1).
    unsigned mx=0,my=0; EXPECT_TRUE(layer.worldToMap(x,y,mx,my)); return layer.getCost(mx,my);
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  rclcpp::Clock::SharedPtr clock;
  std::unique_ptr<tf2_ros::Buffer> tf;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> grid;
  rclcpp::CallbackGroup::SharedPtr group;
  std::unique_ptr<g1_navigation::ConfirmedObstacleLayer> confirmed;
  std::unique_ptr<nav2_costmap_2d::ObstacleLayer> baseline;
};

TEST_F(ObstacleEvidence, StandingPersonStillUsesBoundedNearAndFarMemory) {
  // Even >2 seconds of observations at changing heights must not make a
  // temporary person permanent after they leave and no ray revisits them.
  for(int i=0;i<=40;++i) {
    const float height=.62f+.1f*(i%3);
    frame(100.+i*.1,{{1.5f,0.f,height,1.f},{.5f,.1f,height,1.f}});
  }
  frame(104.7,{{3.f,2.f,0.f,0.f}});
  EXPECT_EQ(cost(*confirmed,1.5,0.),LETHAL_OBSTACLE);
  frame(104.9,{{3.f,2.f,0.f,0.f}});
  EXPECT_EQ(cost(*confirmed,1.5,0.),FREE_SPACE);
  EXPECT_EQ(cost(*confirmed,.5,.1),LETHAL_OBSTACLE);
  frame(107.1,{{3.f,2.f,0.f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1),FREE_SPACE);
}

TEST_F(ObstacleEvidence, NativeLayerKeepsAnUnsweptPedestrianCellIndefinitely) {
  frame(100., {{1.5f,0.f,.7f,1.f}});
  for (int i=1;i<=60;++i) frame(100.+i*.1, {{3.f,2.f,0.f,0.f}});
  EXPECT_EQ(cost(*baseline,1.5,0.), LETHAL_OBSTACLE);
  EXPECT_EQ(cost(*confirmed,1.5,0.), FREE_SPACE);
}

TEST_F(ObstacleEvidence, OneNearScanAndDuplicatePointsCannotFlashAnInflatedObstacle) {
  nearFootprint();std::vector<Point> speckles(100,Point{.275f,.025f,1.25f,1.f});
  frame(100.,speckles);EXPECT_NE(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
  at(100.05);update();EXPECT_NE(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
  frame(100.1,{{.275f,.025f,1.25f,1.f}});
  EXPECT_EQ(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, SeparatedNearSpecklesCannotConfirmEachOther) {
  nearFootprint();frame(100.,{{.275f,.025f,1.25f,1.f}});
  frame(100.6,{{.275f,.025f,1.25f,1.f}});
  EXPECT_NE(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
  frame(100.7,{{.275f,.025f,1.25f,1.f}});
  EXPECT_EQ(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, AScanWithoutThePendingHitBreaksNearConfirmation) {
  nearFootprint();frame(100.,{{.275f,.025f,1.25f,1.f}});
  frame(100.1,{{2.f,2.f,.7f,1.f}});
  frame(100.2,{{.275f,.025f,1.25f,1.f}});
  EXPECT_NE(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
  frame(100.3,{{.275f,.025f,1.25f,1.f}});
  EXPECT_EQ(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, MoreDistantObstacleStillMarksOnItsFirstScan) {
  nearFootprint();frame(100.,{{.8f,.025f,.7f,1.f}});
  EXPECT_EQ(cost(*confirmed,.8f,.025f),LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, PendingHeightCannotKeepAClearedConfirmedHeightLethal) {
  nearFootprint();frame(100.,{{.275f,.025f,1.25f,1.f}});
  frame(100.1,{{.275f,.025f,1.25f,1.f}});
  EXPECT_EQ(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
  frame(100.2,{{.275f,.025f,.7f,1.f},{1.1f,.1f,1.1f,0.f}});
  frame(100.3,{{1.1f,.1f,1.1f,0.f}});
  EXPECT_NE(cost(*confirmed,.275f,.025f),LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, ScanMotionClearsOnlyTheMeasuredRayNotAnInventedCommonOrigin) {
  frame(100.,{{.5f,0.f,.7f,1.f},{.5f,.5f,.7f,1.f}});
  rayFrame(100.1,{0.f,1.f,1.3f});rayFrame(100.2,{0.f,1.f,1.3f});
  EXPECT_EQ(cost(*confirmed,.5f,.5f),FREE_SPACE);
  EXPECT_EQ(cost(*confirmed,.5f,0.f),LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, ExplicitOdomRayOriginsTransformIntoTheGlobalMap) {
  auto obs=observation(100.,{{1.f,0.f,.1f,0.f}});
  auto& cloud=*obs.cloud_;sensor_msgs::PointCloud2Modifier mod(cloud);
  mod.setPointCloud2Fields(3,"ray_odom_x",1,7,"ray_odom_y",1,7,"ray_odom_z",1,7);mod.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x(cloud,"ray_odom_x"),y(cloud,"ray_odom_y"),z(cloud,"ray_odom_z");
  *x=1.;*y=0.;*z=1.3;
  geometry_msgs::msg::TransformStamped t;t.header.frame_id="map";t.child_frame_id="odom";
  t.transform.translation.x=10.;t.transform.translation.y=20.;
  t.transform.rotation.z=std::sin(M_PI/4);t.transform.rotation.w=std::cos(M_PI/4);
  ASSERT_TRUE(tf->setTransform(t,"test",true));
  std::vector<geometry_msgs::msg::Point> origins;
  ASSERT_TRUE(g1_navigation::measuredRayOrigins(obs,"map",tf.get(),origins));
  ASSERT_EQ(origins.size(),1u);EXPECT_NEAR(origins[0].x,10.,1e-6);EXPECT_NEAR(origins[0].y,21.,1e-6);EXPECT_NEAR(origins[0].z,1.3,1e-6);
  *x=std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(g1_navigation::measuredRayOrigins(obs,"map",tf.get(),origins));
}

TEST_F(ObstacleEvidence, NearbyUnsupportedHistoryHasLongerBoundedHold) {
  frame(100., {{.5f,.1f,.7f,1.f}});
  frame(100.1, {{.5f,.1f,.7f,1.f}});
  frame(102., {{3.f,2.f,0.f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), LETHAL_OBSTACLE);
  frame(103.2, {{3.f,2.f,0.f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), FREE_SPACE);
}

TEST_F(ObstacleEvidence, SingleScanDoorEdgeUsesShortHoldEvenWhenNearby) {
  nearFootprint();
  const std::vector<Point> door{{.525f,.025f,.7f,1.f}};
  auto first = door;
  first.insert(first.end(), 5, Point{.425f,.025f,1.2f,1.f});
  frame(100., first);
  EXPECT_EQ(cost(*confirmed,.425f,.025f), LETHAL_OBSTACLE);
  frame(100.1, door);
  frame(100.7, door);
  EXPECT_EQ(cost(*confirmed,.425f,.025f), LETHAL_OBSTACLE);
  frame(100.9, door);
  EXPECT_EQ(cost(*confirmed,.425f,.025f), FREE_SPACE);
  EXPECT_EQ(cost(*confirmed,.525f,.025f), LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, NewPendingHeightDoesNotProlongAnOldConfirmedHeight) {
  nearFootprint();
  frame(100., {{.275f,.025f,1.2f,1.f}});
  frame(100.1, {{.275f,.025f,1.2f,1.f}});
  frame(102.9, {{.275f,.025f,.6f,1.f}});
  EXPECT_EQ(cost(*confirmed,.275f,.025f), LETHAL_OBSTACLE);
  frame(103., {{3.f,2.f,0.f,0.f}});
  frame(103.2, {{.275f,.025f,.6f,1.f}});
  EXPECT_EQ(cost(*confirmed,.275f,.025f), FREE_SPACE);
}

TEST_F(ObstacleEvidence, RepeatedFreshFurnitureHitsNeverAgeOut) {
  for (int i=0;i<100;++i) frame(100.+i*.1, {{1.5f,0.f,.7f,1.f}});
  EXPECT_EQ(cost(*confirmed,1.5,0.), LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, LocalLayerKeepsShortMemoryEvenAfterLongObservation) {
  for(int i=0;i<=21;++i)frame(100.+i*.1,{{1.5f,0.f,.7f,1.f}});
  frame(104.,{{3.f,2.f,0.f,0.f}});
  EXPECT_EQ(cost(*confirmed,1.5,0.),FREE_SPACE);
}

TEST_F(ObstacleEvidence, ForegroundOcclusionRetainsTheHiddenObject) {
  frame(100., {{1.5f,0.f,1.f,1.f}});
  for (int i=1;i<100;++i) frame(100.+i*.1, {{.75f,0.f,1.15f,1.f}});
  EXPECT_EQ(cost(*confirmed,1.5,0.), LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, SensorOutageDoesNotExpireOrDeclareHistoryCurrent) {
  frame(100., {{1.5f,0.f,.7f,1.f}});
  at(110.); update();
  EXPECT_EQ(cost(*confirmed,1.5,0.), LETHAL_OBSTACLE);
  EXPECT_FALSE(confirmed->isCurrent());
}

TEST_F(ObstacleEvidence, ReplayedOrStaleFreeRaysCannotEraseHistory) {
  frame(100., {{.5f,.1f,.7f,1.f}});
  at(101.);
  auto old=observation(99., {{1.f,.2f,.1f,0.f}});
  confirmed->clearStaticObservations(true,true);
  confirmed->addStaticObservation(old,false,true);update();
  EXPECT_EQ(cost(*confirmed,.5,.1), LETHAL_OBSTACLE);
  EXPECT_FALSE(confirmed->isCurrent());
}

TEST_F(ObstacleEvidence, AHighRayDoesNotImmediatelyEraseALowObject) {
  frame(100., {{.5f,.1f,.3f,1.f}});
  frame(100.1, {{.5f,.1f,.3f,1.f}});
  for (int i=2;i<=10;++i) frame(100.+i*.1, {{2.f,.4f,2.f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, NearCellNeedsTwoIndependentHeightMatchedFreeScans) {
  frame(100., {{.5f,.1f,.7f,1.f}});
  frame(100.1, {{1.f,.2f,.1f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), LETHAL_OBSTACLE);
  frame(100.2, {{1.f,.2f,.1f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), FREE_SPACE);
}

TEST_F(ObstacleEvidence, ANewHitResetsFreeConfirmation) {
  frame(100., {{.5f,.1f,.7f,1.f}});
  frame(100.1, {{1.f,.2f,.1f,0.f}});
  frame(100.2, {{.5f,.1f,.7f,1.f}});
  frame(100.3, {{1.f,.2f,.1f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), LETHAL_OBSTACLE);
  frame(100.4, {{1.f,.2f,.1f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), FREE_SPACE);
}

TEST_F(ObstacleEvidence, ARepeatedScanDoesNotCountAsAnotherFreeConfirmation) {
  frame(100., {{.5f,.1f,.7f,1.f}});
  frame(100.1, {{1.f,.2f,.1f,0.f}});
  frame(100.1, {{1.f,.2f,.1f,0.f}});
  EXPECT_EQ(cost(*confirmed,.5,.1), LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, AResetDoesNotEraseUnobservedObstacles) {
  frame(100., {{.5f,.1f,.7f,1.f}});
  confirmed->reset();
  EXPECT_EQ(cost(*confirmed,.5,.1), LETHAL_OBSTACLE);
}

TEST_F(ObstacleEvidence, RemovingDynamicHistoryCannotEraseTheStaticMap) {
  frame(100., {{1.5f,0.f,.7f,1.f}});
  frame(102., {{3.f,2.f,0.f,0.f}});
  auto* master=grid->getCostmap();unsigned mx=0,my=0;
  ASSERT_TRUE(master->worldToMap(1.5,0.,mx,my));master->setCost(mx,my,LETHAL_OBSTACLE);
  confirmed->updateCosts(*master,0,0,master->getSizeInCellsX(),master->getSizeInCellsY());
  EXPECT_EQ(master->getCost(mx,my),LETHAL_OBSTACLE);
}
}  // namespace
