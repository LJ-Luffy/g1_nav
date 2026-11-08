#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
// Exercise the production scan classification, including height and ray labels.
#define main converter_executable_main
#include "../src/livox_cloud_converter.cpp"
#undef main

namespace {
NavigationFilter nearFilter(double seconds) {
  NavigationFilter f;f.motion.ready=true;f.motion.knots={tf2::Transform::getIdentity()};
  f.motion.stamp=rclcpp::Time(int64_t(seconds*1e9));
  f.sensor_to_base=f.sensor_to_footprint=tf2::Transform::getIdentity();
  f.footprint={.1,.225,.1,-.225,-.1,-.225,-.1,.225};return f;
}
livox_ros_driver2::msg::CustomMsg darkPoint(float x=.35f,float y=0.f,float z=0.f,uint8_t signal=1) {
  livox_ros_driver2::msg::CustomMsg scan;livox_ros_driver2::msg::CustomPoint p;
  p.x=x;p.y=y;p.z=z;p.reflectivity=signal;p.tag=0;scan.points={p};return scan;
}
void validMask(const livox_ros_driver2::msg::CustomMsg& scan,NavigationFilter& f) {
  f.valid_returns=navigation_return_mask(scan,.2,12.);
}
}

TEST(NearFieldSupport, IsolatedTagZeroWeakReturnNeitherMarksNorInventsFreeSpace) {
  auto scan=darkPoint(.02,.27,.22);auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  const auto result=support.apply(scan,f,.5);
  EXPECT_EQ(result.candidates,1u);EXPECT_EQ(result.rejected,1u);EXPECT_EQ(f.valid_returns[0],0);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.)->width,1u); // Mapping input is independent.
}
TEST(NearFieldSupport, BrightThinObjectAndMoreDistantDarkObjectAreImmediate) {
  auto scan=darkPoint(.35,0,0,2);scan.points.push_back(darkPoint(.6).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).candidates,0u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1}));
}
TEST(NearFieldSupport, SpatiallySupportedDarkSurfaceNeedsNoExtraFrame) {
  auto scan=darkPoint();for(float y:{.01f,.02f,.03f})scan.points.push_back(darkPoint(.35,y).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  const auto stats=support.apply(scan,f,.5);EXPECT_EQ(stats.spatial,4u);EXPECT_EQ(stats.rejected,0u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1}));
}
TEST(NearFieldSupport, AStrongNeighbourPreservesAWeakBoundaryPointImmediately) {
  auto scan=darkPoint();scan.points.push_back(darkPoint(.35,.02,0,5).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).spatial,1u);EXPECT_EQ(f.valid_returns[0],1);
}
TEST(NearFieldSupport, BodyReturnCannotVouchForAnExternalWeakPoint) {
  auto scan=darkPoint(.1,.22,0,10);scan.points.push_back(darkPoint(.14,.25,0).points.front());
  auto f=nearFilter(10.);f.sensor_to_base=f.sensor_to_footprint=
      tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.1});validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,1u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,0}));
  auto clearing=make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing);
  EXPECT_EQ(clearing->width,1u);EXPECT_EQ(marking_cloud(*clearing)->width,0u);
}
TEST(NearFieldSupport, ExternalNearContactPointRetainsImmediateProtection) {
  auto scan=darkPoint(.11,.1,.2);auto f=nearFilter(10.);
  // This geometry fixture puts a return at 1.5 m, above the 1.4 m body core.
  // Give it an explicit height range, independent of the runtime defaults.
  f.obstacle_max_height=1.70;
  f.sensor_to_base=f.sensor_to_footprint=tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.3});
  validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,0u);EXPECT_EQ(f.valid_returns[0],1);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,1u);
}
TEST(NearFieldSupport, MovingDarkSurfaceIsNotForcedToWaitForTemporalConfirmation) {
  NearFieldSupport support;
  for(int frame=0;frame<3;++frame) {
    auto scan=darkPoint(.30f+.06f*frame);
    for(float y:{.01f,.02f,.03f})scan.points.push_back(darkPoint(.30f+.06f*frame,y).points.front());
    auto f=nearFilter(10.+frame*.1);validMask(scan,f);
    EXPECT_EQ(support.apply(scan,f,.5).spatial,4u);
    EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1}));
  }
}
TEST(NearFieldSupport, TwoWeakSpecklesAndIntermittentHitsCannotSelfValidate) {
  auto scan=darkPoint();scan.points.push_back(darkPoint(.35,.02).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,2u);
  f=nearFilter(10.2);validMask(scan,f);EXPECT_EQ(support.apply(scan,f,.5).rejected,2u);
}
TEST(NearFieldSupport, ConfirmedDarkThinObjectSurvivesABriefSamplingGap) {
  auto scan=darkPoint();auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;support.apply(scan,f,.5);
  f=nearFilter(10.1);validMask(scan,f);EXPECT_EQ(support.apply(scan,f,.5).rejected,1u);
  f=nearFilter(10.2);validMask(scan,f);EXPECT_EQ(support.apply(scan,f,.5).temporal,1u);
  auto empty=livox_ros_driver2::msg::CustomMsg();f=nearFilter(10.3);validMask(empty,f);support.apply(empty,f,.5);
  f=nearFilter(10.4);validMask(scan,f);EXPECT_EQ(support.apply(scan,f,.5).temporal,1u);
}
TEST(NearFieldSupport, DuplicateReturnsAndRepeatedFrameCannotConfirmThemselves) {
  auto scan=darkPoint();scan.points.assign(4,scan.points.front());auto f=nearFilter(10.);validMask(scan,f);
  NearFieldSupport support;EXPECT_EQ(support.apply(scan,f,.5).rejected,4u);
  EXPECT_THROW(support.apply(scan,f,.5),std::runtime_error);
}
TEST(NearFieldSupport, IndependentObservationConfirmsADarkThinObjectInOdom) {
  const tf2::Vector3 obstacle(.43,.02,.0);
  auto first=darkPoint(obstacle.x(),obstacle.y());auto a=nearFilter(10.);validMask(first,a);
  NearFieldSupport support;EXPECT_EQ(support.apply(first,a,.5).rejected,1u);
  auto b=nearFilter(10.1);tf2::Quaternion q;q.setRPY(0,0,.2);
  b.motion.end_in_odom=tf2::Transform(q,{.05,.01,0.});
  const auto measured=b.motion.end_in_odom.inverse()*obstacle;
  auto second=darkPoint(measured.x(),measured.y(),measured.z());validMask(second,b);
  EXPECT_EQ(support.apply(second,b,.5).rejected,1u);
  b.motion.stamp=rclcpp::Time(int64_t(10.2*1e9));validMask(second,b);
  EXPECT_EQ(support.apply(second,b,.5).temporal,1u);EXPECT_EQ(b.valid_returns[0],1);
  auto empty=livox_ros_driver2::msg::CustomMsg();auto c=nearFilter(10.3);validMask(empty,c);
  support.apply(empty,c,.5);EXPECT_EQ(make_cloud(empty,.2,12.,&c)->width,0u); // No cached point output.
}
TEST(NearFieldSupport, SensorLockedArtifactIsNotAStationaryWorldObstacle) {
  auto scan=darkPoint();auto a=nearFilter(10.);validMask(scan,a);NearFieldSupport support;
  support.apply(scan,a,.5);
  auto b=nearFilter(10.1);b.motion.end_in_odom.setOrigin({.1,0.,0.});validMask(scan,b);
  EXPECT_EQ(support.apply(scan,b,.5).rejected,1u);
}
TEST(NearFieldSupport, ExpiredEvidenceAndClockResetCannotValidateAWeakPoint) {
  auto scan=darkPoint();auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;support.apply(scan,f,.5);
  f=nearFilter(10.4);validMask(scan,f);EXPECT_EQ(support.apply(scan,f,.5).rejected,1u);
  f=nearFilter(5.);validMask(scan,f);EXPECT_EQ(support.apply(scan,f,.5).rejected,1u);
  f.motion.ready=false;EXPECT_THROW(support.apply(scan,f,.5),std::runtime_error);
}
TEST(NearFieldSupport, AnObjectEnteringTheNearRangeKeepsItsExistingWorldEvidence) {
  auto a=nearFilter(10.);auto first=darkPoint(.52);validMask(first,a);NearFieldSupport support;
  EXPECT_EQ(support.apply(first,a,.5).rejected,0u);
  auto b=nearFilter(10.1);b.motion.end_in_odom.setOrigin({.07,0.,0.});auto second=darkPoint(.45);validMask(second,b);
  EXPECT_EQ(support.apply(second,b,.5).temporal,1u);EXPECT_EQ(b.valid_returns[0],1);
}

TEST(Mid360Confidence, IsolatedWeakReturnCannotMarkOrInventAClearingRay) {
  livox_ros_driver2::msg::CustomMsg scan;
  livox_ros_driver2::msg::CustomPoint p;p.x=.15;p.y=-.26;p.z=1.2;p.tag=0x10;
  scan.points.push_back(p);
  NavigationFilter f;f.sensor_to_footprint=f.sensor_to_base=tf2::Transform::getIdentity();
  f.footprint={.1,.225,.1,-.225,-.1,-.225,-.1,.225};
  f.valid_returns=navigation_return_mask(scan,.2,12.);
  ASSERT_EQ(f.valid_returns.size(),1u);EXPECT_EQ(f.valid_returns[0],0);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
  // The raw mapping/localization branch keeps its existing contract.
  EXPECT_EQ(make_cloud(scan,.2,12.)->width,1u);
  scan.points[0].tag=0;f.valid_returns=navigation_return_mask(scan,.2,12.);
  EXPECT_EQ(f.valid_returns[0],1); // Never require density for a normal thin object.
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,1u);
}

TEST(Mid360Confidence, DenseWeakSurfaceAndNormalNeighbourRemainImmediatelyVisible) {
  livox_ros_driver2::msg::CustomMsg scan;
  for(int i=0;i<4;++i) {
    livox_ros_driver2::msg::CustomPoint p;p.x=.5+.01*i;p.y=.5;p.z=.8;p.tag=0x10;
    scan.points.push_back(p);
  }
  livox_ros_driver2::msg::CustomPoint normal;normal.x=.8;normal.y=.2;normal.z=.8;
  scan.points.push_back(normal);normal.x+=.02;normal.tag=0x10;scan.points.push_back(normal);
  const auto mask=navigation_return_mask(scan,.2,12.);
  EXPECT_EQ(std::count(mask.begin(),mask.end(),uint8_t(1)),6);
  // Duplicated messages/coordinates alone do not establish a real surface.
  scan.points.assign(4,normal);
  const auto duplicates=navigation_return_mask(scan,.2,12.);
  EXPECT_EQ(std::count(duplicates.begin(),duplicates.end(),uint8_t(1)),0);
}

TEST(ScanMotion, FixedChairReturnsShareOneFrameAndRetainTheirActualRayOrigins) {
  NavigationFilter f;f.sensor_to_base=f.sensor_to_footprint=tf2::Transform::getIdentity();
  f.footprint={.1,.225,.1,-.225,-.1,-.225,-.1,.225};f.scan_duration_ns=100000000;
  f.motion.ready=true;f.motion.stamp.sec=11;
  tf2::Quaternion q;q.setRPY(.04,-.05,.08);
  f.motion.knots={tf2::Transform(q,{-.05,.01,.015}),tf2::Transform::getIdentity()};
  f.motion.end_in_odom=tf2::Transform(tf2::Quaternion::getIdentity(),{10.,20.,1.3});
  const tf2::Vector3 chair(1.,.3,.7);
  livox_ros_driver2::msg::CustomMsg scan;scan.header.stamp.sec=10;
  double uncorrected_spread=0;
  for(int i=0;i<=10;++i) {
    const auto point=f.motion.at(i/10.).inverse()*chair;
    livox_ros_driver2::msg::CustomPoint p;p.x=point.x();p.y=point.y();p.z=point.z();p.offset_time=i*10000000;
    scan.points.push_back(p);uncorrected_spread=std::max(uncorrected_spread,(point-chair).length());
  }
  ASSERT_GT(uncorrected_spread,.05);
  auto cloud=make_cloud(scan,0.,10.,&f,NavigationCloud::Clearing);
  ASSERT_EQ(cloud->width,11u);EXPECT_EQ(cloud->header.stamp.sec,11);
  sensor_msgs::PointCloud2ConstIterator<float> x(*cloud,"x"),y(*cloud,"y"),z(*cloud,"z"),
      ox(*cloud,"ray_odom_x"),oy(*cloud,"ray_odom_y"),oz(*cloud,"ray_odom_z"),label(*cloud,"obstacle");
  for(int i=0;i<=10;++i,++x,++y,++z,++ox,++oy,++oz,++label) {
    EXPECT_NEAR(*x,chair.x(),1e-6);EXPECT_NEAR(*y,chair.y(),1e-6);EXPECT_NEAR(*z,chair.z(),1e-6);
    const auto origin=f.motion.end_in_odom*f.motion.at(i/10.).getOrigin();
    EXPECT_NEAR(*ox,origin.x(),2e-6);EXPECT_NEAR(*oy,origin.y(),2e-6);EXPECT_NEAR(*oz,origin.z(),2e-6);
    EXPECT_EQ(*label,1.f);
  }
}

TEST(ScanMotion, WalkingTiltDoesNotCreateAboveFloorObstacleReturns) {
  NavigationFilter f;f.sensor_to_base=f.sensor_to_footprint=tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.3});
  f.footprint={.1,.225,.1,-.225,-.1,-.225,-.1,.225};f.scan_duration_ns=100000000;
  f.motion.ready=true;f.motion.stamp.sec=11;
  for(int i=0;i<=10;++i) {
    tf2::Quaternion q;q.setRPY(.025*std::sin(i*.4),.05*std::sin(i*.5),.02*std::sin(i*.3));
    f.motion.knots.emplace_back(q,tf2::Vector3(.02*std::sin(i*.5),0.,.015*std::sin(i*.4)));
  }
  livox_ros_driver2::msg::CustomMsg scan;
  for(int ix=-18;ix<=18;++ix)for(int iy=-18;iy<=18;++iy) {
    const double fraction=((ix+18)*37+iy+18)%101/100.;
    const auto p=f.motion.at(fraction).inverse()*tf2::Vector3(ix*.1,iy*.1,-1.3);
    livox_ros_driver2::msg::CustomPoint point;point.x=p.x();point.y=p.y();point.z=p.z();
    point.offset_time=uint32_t(fraction*f.scan_duration_ns);scan.points.push_back(point);
  }
  auto aligned=make_cloud(scan,0.,10.,&f,NavigationCloud::All);
  size_t support=0;std::string failure;
  ASSERT_TRUE(fit_ground(*aligned,f,support,&failure))<<failure;
  EXPECT_NEAR(-f.ground.w()/f.ground.z(),0.,1e-5);
  auto labelled=make_cloud(scan,0.,10.,&f,NavigationCloud::Clearing);
  auto marking=marking_cloud(*labelled);EXPECT_EQ(marking->width,0u);
}

TEST(SelfFilter, RigidBodyIsClassifiedBeforeWorldMotionDeskew) {
  auto f=nearFilter(10.);f.scan_duration_ns=100000000;
  f.sensor_to_base=tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.3});
  // Scan motions of this order occur in the real walking log. The body
  // follows the sensor, whereas an external wall belongs to the fixed world.
  f.motion.knots={tf2::Transform(tf2::Quaternion::getIdentity(),{0.,.07,0.}),
                  tf2::Transform::getIdentity()};
  const tf2::Vector3 shoulder(.08,.23,-.15);
  EXPECT_TRUE(self_return(f,shoulder,0.,1.15));
  f.motion.knots.front().setOrigin({0.,-.07,0.});
  EXPECT_FALSE(self_return(f,tf2::Vector3(.08,.29,-.15),0.,1.15));
  auto scan=darkPoint(.08,.29,-.15,5);
  auto cloud=make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing);
  ASSERT_EQ(marking_cloud(*cloud)->width,1u);
}

TEST(LivoxConfidence, EveryConfidenceGroupIsCheckedBeforeMarkingAndClearing) {
  for(uint8_t tag : {0x02,0x03,0x08,0x0c,0x20,0x30,0x12,0x18}) {
    auto scan=darkPoint(.35,0.,0.,20);scan.points.front().tag=tag;
    // Strong adjacent points cannot rescue a low-confidence/dust/glue return.
    for(float y:{.01f,.02f,.03f})scan.points.push_back(darkPoint(.35,y,0.,20).points.front());
    auto f=nearFilter(10.);validMask(scan,f);
    EXPECT_EQ(f.valid_returns.front(),0)<<int(tag);
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,3u);
    EXPECT_EQ(make_cloud(scan,.2,12.)->width,(tag&0x30)>=0x20?3u:4u); // Raw branch unchanged.
  }
  for(uint8_t tag : {0x01,0x04,0x10,0x15}) {
    auto scan=darkPoint(.35,0.,0.,20);scan.points.front().tag=tag;
    auto f=nearFilter(10.);validMask(scan,f);EXPECT_EQ(f.valid_returns.front(),0)<<int(tag);
    scan.points.push_back(darkPoint(.35,.02,0.,20).points.front());
    validMask(scan,f);EXPECT_EQ(f.valid_returns.front(),1)<<int(tag);
  }
}

TEST(LivoxConfidence, BoundedEvidenceRetainsOriginalTagAndSignalAfterRejection) {
  auto scan=darkPoint(.35,0.,0.,7);scan.points.front().tag=0x02;
  for(int i=0;i<20;++i)scan.points.push_back(darkPoint(.40+i*.01,.02,0.,30).points.front());
  auto f=nearFilter(10.);f.sensor_to_base=tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.3});
  validMask(scan,f);const auto evidence=nlohmann::json::parse(near_return_evidence(scan,f));
  ASSERT_EQ(evidence.size(),8u);
  EXPECT_EQ(evidence[0]["tag"],2);EXPECT_EQ(evidence[0]["reflectivity"],7);
  EXPECT_EQ(evidence[0]["accepted"],false);
  EXPECT_EQ(evidence[1]["accepted"],true);
}

TEST(SelfFilter, UpperBodyUncertaintyDoesNotEraseLowOrExternalObstacles) {
  NavigationFilter f;
  f.sensor_to_footprint=f.sensor_to_base=tf2::Transform::getIdentity();
  f.footprint={.1,.225,.1,-.225,-.1,-.225,-.1,.225};
  f.ground=Eigen::Vector4f(0,0,1,0);
  // A valid articulated model selects the existing upper-body core branch.
  SelfShape unused;unused.sensor_low=tf2::Vector3(10,10,10);
  unused.sensor_high=tf2::Vector3(11,11,11);f.self_shapes={unused};
  f.self_low=unused.sensor_low;f.self_high=unused.sensor_high;
  livox_ros_driver2::msg::CustomMsg scan;
  for(const auto& p:std::vector<std::vector<float>>{
      {-.007f,.230f,1.103f}, // Recorded shoulder-height boundary return.
      {.115f,.220f,1.10f}, // Inside the existing 2 cm model budget.
      {.115f,.220f,.20f},  // Low external object: must remain.
      {.200f,.225f,1.10f}}) { // External object beyond the body budget.
    livox_ros_driver2::msg::CustomPoint point;
    point.x=p[0];point.y=p[1];point.z=p[2];scan.points.push_back(point);
  }
  auto labelled=make_cloud(scan,0.,10.,&f,NavigationCloud::Clearing);
  ASSERT_EQ(labelled->width,4u); // Body return still bounds a real clearing ray.
  sensor_msgs::PointCloud2ConstIterator<float> flag(*labelled,"obstacle");
  EXPECT_EQ(*flag,0.f);++flag;EXPECT_EQ(*flag,0.f);
  ++flag;EXPECT_EQ(*flag,1.f);++flag;EXPECT_EQ(*flag,1.f);
  EXPECT_EQ(marking_cloud(*labelled)->width,2u);
}

TEST(SelfFilter, WalkingRollCannotTurnTheShoulderIntoAnObstacleOrEraseItsNeighbour) {
  for (double roll : {-.08, .08}) {
    auto f=nearFilter(10.);
    tf2::Quaternion q;q.setRPY(roll,0.,0.);
    f.sensor_to_footprint=tf2::Transform(q,tf2::Vector3(0,0,0));
    // A valid measured model leaves the existing upper-body core enabled.
    SelfShape unused;unused.sensor_low=tf2::Vector3(10,10,10);
    unused.sensor_high=tf2::Vector3(11,11,11);f.self_shapes={unused};
    f.self_low=unused.sensor_low;f.self_high=unused.sensor_high;
    for (double side : {-1.,1.}) {
      // Coordinates retained in the real test at 1793624961 / 1793624979.
      const tf2::Vector3 shoulder(.051,side*.222,1.054);
      EXPECT_TRUE(self_return(f,shoulder,0.,1.054));
      // Roll projects this external point into the flat navigation footprint;
      // it is still outside the physical body and must remain an obstacle.
      EXPECT_FALSE(self_return(f,tf2::Vector3(.051,side*.29,1.054),0.,1.054));
      EXPECT_FALSE(self_return(f,tf2::Vector3(.051,side*.222,.30),0.,.30));
      auto scan=darkPoint(.051,side*.222,1.054,5);
      scan.points.push_back(darkPoint(.051,side*.29,1.054,5).points.front());
      scan.points.push_back(darkPoint(.051,side*.222,.30,5).points.front());
      const auto clearing=make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing);
      EXPECT_EQ(clearing->width,3u); // Only measured, bounded free ray segments.
      EXPECT_EQ(marking_cloud(*clearing)->width,2u); // External object + chair leg.
    }
  }
}
