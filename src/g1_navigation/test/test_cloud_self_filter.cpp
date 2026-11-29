#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <thread>
#include <tf2_ros/static_transform_broadcaster.h>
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

TEST(ScanReference, ShortRetainedReturnGapDoesNotWaitForAnotherFullScan) {
  const int64_t begin=10000000000,end=begin+100000000;
  EXPECT_EQ(scan_reference(begin,end,end-2281000),end-2281000);
  EXPECT_EQ(scan_reference(begin,end,end-5000000),end-5000000);
  EXPECT_EQ(scan_reference(begin,end,end-5000001),end);
  EXPECT_EQ(scan_reference(begin,end,begin-1),end);
  EXPECT_EQ(scan_reference(begin,end,end+1),end);
}

TEST(ScanReference, UnsupportedTailCannotMarkClearOrSupportAnotherPoint) {
  auto scan=livox_ros_driver2::msg::CustomMsg();scan.header.stamp.sec=10;
  for(uint32_t offset:{90000000u,97719000u,99000000u,100000000u}) {
    livox_ros_driver2::msg::CustomPoint p;p.x=.35;p.y=float(offset)*1e-10;p.z=.2;
    p.offset_time=offset;p.reflectivity=8;scan.points.push_back(p);
  }
  auto f=nearFilter(10.097719);f.scan_duration_ns=100000000;
  f.valid_returns=navigation_return_mask(scan,.2,12.,97719000);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,0,0}));
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,2u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,2u);
  EXPECT_EQ(make_cloud(scan,.2,12.)->width,4u);
  scan.points.resize(2);scan.points[0].tag=0x10;scan.points[1].tag=0;
  scan.points[1].offset_time=99000000;
  EXPECT_EQ(navigation_return_mask(scan,.2,12.),(std::vector<uint8_t>{1,1}));
  EXPECT_EQ(navigation_return_mask(scan,.2,12.,97719000),(std::vector<uint8_t>{0,0}));
}

TEST(SelfFilterBounds, CoversRotationExtremaBetweenScanSamples) {
  SelfShape shape;shape.link="moving_arm";shape.low={.9,.3,-.01};shape.high={1.,.41421356,.01};
  shape.begin=tf2::Transform::getIdentity();
  shape.end=tf2::Transform(tf2::Quaternion(tf2::Vector3(0,0,1),M_PI/2));
  shape.prepareBounds(0.);
  const double f=.25;
  const tf2::Transform at(shape.begin.getRotation().slerp(shape.end.getRotation(),f));
  const auto point=at.inverse()*tf2::Vector3(.999,.413,0.);
  // The old three-sample bound had max X=1; this measured body return is
  // outside it despite lying inside the exact link at acquisition time.
  EXPECT_GT(point.x(),1.07);EXPECT_TRUE(shape.contains(point,f,0.));
  EXPECT_FALSE(shape.contains(at.inverse()*tf2::Vector3(1.03,.413,0.),f,0.));
}

TEST(SelfFilter, UpperCoreFollowsTheSensorWhileRootCoordinatesFollowTheWaist) {
  auto filter=nearFilter(10.);
  filter.sensor_to_core=tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.3});
  filter.sensor_to_base=tf2::Transform(tf2::Quaternion(tf2::Vector3(0,1,0),.15),{.1,0.,1.28});
  // A rigid upper-body return must remain its own return as waist articulation
  // changes the sensor->root transform. External points remain obstacles.
  EXPECT_TRUE(self_return(filter,{.08,.23,-.1},.5,1.2));
  EXPECT_FALSE(self_return(filter,{.25,.30,-.1},.5,1.2));
}
TEST(SelfFilterBounds, ContinuousSweepBoundDoesNotExpandThePhysicalRemovalModel) {
  SelfShape shape;shape.low={-.03,-.02,-.3};shape.high={.03,.02,.1};
  shape.begin=tf2::Transform(tf2::Quaternion(tf2::Vector3(1,0,0),-.7),{.1,.2,.3});
  shape.end=tf2::Transform(tf2::Quaternion(tf2::Vector3(0,1,0),1.),{.2,-.1,.4});
  shape.prepareBounds(.02);
  for(int i=0;i<=200;++i) {
    const double f=double(i)/200;
    const tf2::Transform at(shape.begin.getRotation().slerp(shape.end.getRotation(),f),
        shape.begin.getOrigin()*(1.-f)+shape.end.getOrigin()*f);
    for(int corner=0;corner<8;++corner) {
      tf2::Vector3 p;for(int axis=0;axis<3;++axis)p[axis]=corner&(1<<axis)?shape.high[axis]+.0199:shape.low[axis]-.0199;
      EXPECT_TRUE(shape.contains(at.inverse()*p,f,.02));
    }
    EXPECT_FALSE(shape.contains(at.inverse()*(shape.high+tf2::Vector3(.021,0,0)),f,.02));
  }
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
  auto scan=darkPoint(.35,0,0,8);scan.points.push_back(darkPoint(.6).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).candidates,0u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1}));
}
TEST(NearFieldSupport, RecordedSignalSixAndSevenDoorSpecklesNeedConfirmation) {
  for(const auto& point:{darkPoint(.226f,.406f,.074f,7),darkPoint(.212f,.408f,.032f,6)}) {
    auto f=nearFilter(10.);validMask(point,f);NearFieldSupport support;
    EXPECT_EQ(support.apply(point,f,.8).rejected,1u);
    EXPECT_EQ(make_cloud(point,.2,12.,&f,NavigationCloud::Marking)->width,0u);
    EXPECT_EQ(make_cloud(point,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
  }
}
TEST(NearFieldSupport, RecordedWeakPairCannotEstablishANearBodyObstacle) {
  // Two sampled returns at 1795006965.944 are only 3.3 cm apart. Signal 5
  // previously counted as an independent bright neighbour for signal 2.
  auto scan=darkPoint(.019,.336,.273,2);
  scan.points.push_back(darkPoint(-.009,.351,.281,5).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,2u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
}
TEST(NearFieldSupport, RecordedUpperBodyEchoUsesHorizontalDistanceRatherThanMappingBlindRange) {
  // Live MID-360 return: sensor range 0.536 m, but only 0.40 m from the
  // robot centre in XY. It previously bypassed the 0.5 m spherical gate.
  auto scan=darkPoint(.116f,-.387f,.352f,3);auto f=nearFilter(40.);
  tf2::Quaternion q;q.setRPY(M_PI,0.,0.);
  f.sensor_to_base=tf2::Transform(q,{-.02,0.,1.265});
  f.sensor_to_core=f.sensor_to_base;
  validMask(scan,f);NearFieldSupport support;
  EXPECT_GT(tf2::Vector3(.116,-.387,.352).length(),.5);
  EXPECT_LT(near_body_range(scan.points[0],&f),.5);
  EXPECT_EQ(support.apply(scan,f,.8).rejected,1u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
  EXPECT_EQ(make_cloud(scan,.5,12.)->width,1u);
}
TEST(NearFieldSupport, ExtendedNearBodyRegionRetainsARealDarkSurfaceAcrossScans) {
  auto scan=darkPoint(.65f,0.f,.40f,4);
  for(float y:{.01f,.02f,.03f})scan.points.push_back(darkPoint(.65f,y,.40f,4).points.front());
  NearFieldSupport support;
  auto f=nearFilter(40.);validMask(scan,f);
  EXPECT_EQ(support.apply(scan,f,.8).rejected,4u);
  f=nearFilter(40.1);validMask(scan,f);
  EXPECT_EQ(support.apply(scan,f,.8).spatial,4u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,4u);
}
TEST(NearFieldSupport, IsolatedSignalFourNeedsIndependentSupportWithoutChangingMapping) {
  auto scan=darkPoint(.35,0.,.2,4);NearFieldSupport support;
  for(int frame=0;frame<3;++frame) {
    auto f=nearFilter(30.+.1*frame);validMask(scan,f);
    const auto stats=support.apply(scan,f,.5);
    EXPECT_EQ(stats.candidates,1u);
    EXPECT_EQ(f.valid_returns[0],frame==2?1:0);
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,frame==2?1u:0u);
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,frame==2?1u:0u);
    EXPECT_EQ(make_cloud(scan,.2,12.)->width,1u);
  }
}
TEST(NearFieldSupport, WeakSurfaceNeedsASecondScanWhileStrongerThinReturnsAreImmediate) {
  auto scan=darkPoint(.35,0.,0.,4);
  for(float y:{.01f,.02f,.03f})scan.points.push_back(darkPoint(.35,y,0.,4).points.front());
  auto f=nearFilter(30.);validMask(scan,f);NearFieldSupport surface;
  EXPECT_EQ(surface.apply(scan,f,.5).rejected,4u);
  f=nearFilter(30.1);validMask(scan,f);
  EXPECT_EQ(surface.apply(scan,f,.5).spatial,4u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1}));
  // A thin normal-strength return, its dark boundary, and a distant dark
  // return do not acquire an extra delay from the one-level adjustment.
  scan=darkPoint(.35,0.,0.,8);
  scan.points.push_back(darkPoint(.35,.02,0.,4).points.front());
  scan.points.push_back(darkPoint(.6,0.,0.,4).points.front());
  f=nearFilter(31.);validMask(scan,f);NearFieldSupport edge;
  EXPECT_EQ(edge.apply(scan,f,.5).spatial,1u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1}));
}
TEST(NearFieldSupport, RecordedIsolatedSignalTwoDoorReturnCannotMarkOrClear) {
  // Raw return associated with the real protection trigger to < 1 micrometre.
  auto scan=darkPoint(.099,.276,.298,2);auto f=nearFilter(10.);
  tf2::Quaternion q;q.setRPY(M_PI,0.,0.);
  f.sensor_to_base=tf2::Transform(q,{.00734,.00490,1.26861});
  validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,1u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.)->width,1u);
}
TEST(NearFieldSupport, RecordedIsolatedSignalThreeDoorReturnNeedsIndependentEvidence) {
  auto scan=darkPoint(.143f,.264f,.040f,3);NearFieldSupport support;
  for(int frame=0;frame<3;++frame) {
    auto f=nearFilter(20.+.1*frame);tf2::Quaternion q;q.setRPY(M_PI,0.,0.);
    f.sensor_to_base=f.sensor_to_footprint=tf2::Transform(q,{0.,0.,1.2654});
    validMask(scan,f);support.apply(scan,f,.5);
    // A single transient echo cannot mark or clear; a stationary real thin
    // obstacle must still become visible after independent repeated scans.
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,frame==2?1u:0u);
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,frame==2?1u:0u);
  }
  for(float y:{.274f,.284f,.294f})scan.points.push_back(darkPoint(.143f,y,.040f,3).points.front());
  auto f=nearFilter(21.);validMask(scan,f);NearFieldSupport surface;
  EXPECT_EQ(surface.apply(scan,f,.5).rejected,4u);
  f=nearFilter(21.1);validMask(scan,f);
  EXPECT_EQ(surface.apply(scan,f,.5).spatial,4u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1}));
}
TEST(NearFieldSupport, TwoWeakSpecklesCannotConfirmANewCluster) {
  auto scan=darkPoint(.35,0.,0.,2);
  scan.points.push_back(darkPoint(.35,.01,0.,2).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,2u);
  for(float y:{.02f,.03f})scan.points.push_back(darkPoint(.35,y,0.,2).points.front());
  f=nearFilter(10.1);validMask(scan,f);
  EXPECT_EQ(support.apply(scan,f,.5).rejected,4u);
  f=nearFilter(10.2);validMask(scan,f);
  EXPECT_EQ(support.apply(scan,f,.5).spatial,4u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1}));
}
TEST(NearFieldSupport, PersistentSignalTwoThinObjectConfirmsInWorldCoordinates) {
  auto scan=darkPoint(.35,0.,0.,2);NearFieldSupport support;
  for(int frame=0;frame<3;++frame) {
    auto f=nearFilter(10.+.1*frame);validMask(scan,f);
    support.apply(scan,f,.5);
    EXPECT_EQ(f.valid_returns[0],frame==2?1:0);
  }
}
TEST(NearFieldSupport, SpatiallySupportedDarkSurfaceConfirmsOnTheSecondFrame) {
  auto scan=darkPoint();for(float y:{.01f,.02f,.03f})scan.points.push_back(darkPoint(.35,y).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,4u);
  f=nearFilter(10.1);validMask(scan,f);
  const auto stats=support.apply(scan,f,.5);EXPECT_EQ(stats.spatial,4u);EXPECT_EQ(stats.rejected,0u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1}));
}
TEST(NearFieldSupport, AStrongNeighbourPreservesAWeakBoundaryPointImmediately) {
  auto scan=darkPoint();scan.points.push_back(darkPoint(.35,.02,0,8).points.front());
  auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).spatial,1u);EXPECT_EQ(f.valid_returns[0],1);
}
TEST(NearFieldSupport, MediumConfidenceClusterDoesNotVouchForANearbyWeakPointInItsFirstScan) {
  for(uint8_t tag:{uint8_t(0x10),uint8_t(0x04),uint8_t(0x01)}) {
    SCOPED_TRACE(int(tag));
    auto scan=darkPoint(.35,0.,0.,1);
    for(int i=1;i<=4;++i) {
      auto point=darkPoint(.35,.008*i,0.,6).points.front();
      point.tag=tag;scan.points.push_back(point);
    }
    auto f=nearFilter(10.);validMask(scan,f);NearFieldSupport support;
    support.apply(scan,f,.5);
    EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{0,0,0,0,0}));
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,0u);
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
    f=nearFilter(10.1);validMask(scan,f);support.apply(scan,f,.5);
    EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1,1}));
  }
}
TEST(NearFieldSupport, MixedConfidenceDarkSurfaceConfirmsOnTheSecondFrame) {
  for(uint8_t tag:{uint8_t(0x10),uint8_t(0x04),uint8_t(0x01)}) {
    SCOPED_TRACE(int(tag));
    auto scan=darkPoint(.35,0.,.2,1);
    for(int i=1;i<=3;++i) {
      auto point=darkPoint(.35,.01*i,.2,2).points.front();
      point.tag=tag;scan.points.push_back(point);
    }
    NearFieldSupport support;
    for(int frame=0;frame<2;++frame) {
      auto f=nearFilter(10.+.1*frame);validMask(scan,f);support.apply(scan,f,.5);
      EXPECT_EQ(f.valid_returns,std::vector<uint8_t>(4,frame?1:0));
      EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,frame?4u:0u);
    }
  }
}
TEST(NearFieldSupport, BorrowedHistoryDoesNotMoveTheReferenceTowardTheRobot) {
  auto surface=darkPoint(.45,0.,0.,10);
  auto f=nearFilter(10.);validMask(surface,f);NearFieldSupport support;
  support.apply(surface,f,.5);
  auto edge=darkPoint(.425,0.,0.,1);
  f=nearFilter(10.1);validMask(edge,f);support.apply(edge,f,.5);
  EXPECT_EQ(f.valid_returns[0],1); // A measured boundary near a confirmed surface.
  auto extension=darkPoint(.40,0.,0.,1);
  f=nearFilter(10.2);validMask(extension,f);support.apply(extension,f,.5);
  EXPECT_EQ(f.valid_returns[0],0); // The borrowed boundary is not a new reference.
  EXPECT_EQ(make_cloud(extension,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
}
TEST(NearFieldSupport, ReobservedBoundaryCanMaintainItsOriginalReferenceAcrossASamplingGap) {
  auto surface=darkPoint(.45,0.,0.,10);
  auto f=nearFilter(10.);validMask(surface,f);NearFieldSupport support;
  support.apply(surface,f,.5);
  auto edge=darkPoint(.425,0.,0.,1);
  for(int frame=1;frame<=6;++frame) {
    const auto scan=frame%2?edge:livox_ros_driver2::msg::CustomMsg();
    f=nearFilter(10.+.1*frame);validMask(scan,f);support.apply(scan,f,.5);
    if(frame%2){EXPECT_EQ(f.valid_returns[0],1);}
  }
  auto extension=darkPoint(.40,0.,0.,1);
  f=nearFilter(10.7);validMask(extension,f);support.apply(extension,f,.5);
  EXPECT_EQ(f.valid_returns[0],0);
}
TEST(NearFieldSupport, MovingSparseWeakObjectConfirmsFromActualConsecutiveObservations) {
  NearFieldSupport support;
  for(int frame=0;frame<6;++frame) {
    auto scan=darkPoint(.45-.025*frame,0.,0.,1);
    auto f=nearFilter(10.+.1*frame);validMask(scan,f);support.apply(scan,f,.5);
    EXPECT_EQ(f.valid_returns[0],frame>=2?1:0);
  }
}
TEST(NearFieldSupport, RecordedDoorClusterCannotUseAnUnconfirmedWeakPointAsItsReference) {
  // The signal=1 / Tag=0 point caused the 1794844497.82 braking stop.
  // Three ambiguous weak neighbours were accepted through that same point,
  // then counted as the three neighbours authorizing it in the next filter.
  livox_ros_driver2::msg::CustomMsg scan;
  for(const auto& p:std::vector<std::array<float,5>>{
      {.195f,-.315f,.112f,1,0},{.196f,-.295f,.132f,2,16},
      {.180f,-.308f,.077f,1,16},{.191f,-.331f,.080f,2,16}}) {
    auto point=darkPoint(p[0],p[1],p[2],p[3]).points.front();point.tag=p[4];scan.points.push_back(point);
  }
  auto f=nearFilter(10.);tf2::Quaternion q;q.setRPY(M_PI,0.,0.);
  f.sensor_to_base=f.sensor_to_footprint=tf2::Transform(q,{0.,0.,1.2654});
  validMask(scan,f);NearFieldSupport support;support.apply(scan,f,.5);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{0,0,0,0}));
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
  // The same geometry backed by a normal-strength real surface remains an
  // immediate obstacle, including its weak boundary returns.
  scan.points.front().reflectivity=8;validMask(scan,f);NearFieldSupport genuine;
  f.motion.stamp=rclcpp::Time(int64_t(10.1e9));genuine.apply(scan,f,.5);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,1,1,1}));
}
TEST(NearFieldSupport, BodyReturnCannotVouchForAnExternalWeakPoint) {
  auto scan=darkPoint(.1,.22,0,10);scan.points.push_back(darkPoint(.14,.25,0).points.front());
  auto f=nearFilter(10.);f.sensor_to_base=f.sensor_to_footprint=
      tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.1});validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,1u);
  EXPECT_EQ(f.valid_returns,(std::vector<uint8_t>{1,0}));
  auto clearing=make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing);
  EXPECT_EQ(clearing->width,1u);EXPECT_EQ(marking_cloud(*clearing,tf2::Transform::getIdentity())->width,0u);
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
TEST(NearFieldSupport, RecordedGaitDeskewCannotExemptExternalWeakReturns) {
  // Six accepted returns from the closed manual door recording. Acquisition
  // Y lies outside the 22.5+2 cm core, but gait deskew moves it inside.
  const std::array<std::array<double,6>,6> samples{{
    {{.027,-.246,.204,.0071,.2445,1.0605}},
    {{-.021,-.260,.207,-.0541,.2421,1.0653}},
    {{.015,.263,.214,-.0270,-.2430,1.0591}},
    {{.018,-.261,.215,-.0256,.2408,1.0544}},
    {{.036,.269,.226,-.0032,-.2402,1.0470}},
    {{.021,.250,.206,-.0031,-.2422,1.0636}}
  }};
  for(const auto& p:samples) {
    auto scan=darkPoint(p[0],p[1],p[2]);auto f=nearFilter(10.);
    tf2::Quaternion q;q.setRPY(M_PI,0.,0.);
    f.sensor_to_base=f.sensor_to_footprint=tf2::Transform(q,{0.,0.,1.2654});
    f.sensor_to_core=f.sensor_to_base;
    const tf2::Vector3 sensor(p[0],p[1],p[2]),aligned(p[3],p[4],p[5]);
    f.motion.knots={tf2::Transform(tf2::Quaternion::getIdentity(),
        f.sensor_to_base.inverse()*aligned-sensor)};
    ASSERT_FALSE(self_return(f,sensor,0.,1.));
    ASSERT_TRUE(inside_core(aligned.x(),aligned.y(),f.footprint,f.self_padding));
    validMask(scan,f);NearFieldSupport support;
    EXPECT_EQ(support.apply(scan,f,.5).rejected,1u);
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
    // The same geometry with an ordinary signal is still an immediate hit.
    scan.points[0].reflectivity=10;validMask(scan,f);NearFieldSupport bright;
    EXPECT_EQ(bright.apply(scan,f,.5).rejected,0u);
    EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,1u);
  }
}
TEST(NearFieldSupport, MovingDarkSurfaceConfirmsAcrossScansWithoutAssumingItIsStationary) {
  NearFieldSupport support;
  for(int frame=0;frame<3;++frame) {
    auto scan=darkPoint(.30f+.06f*frame);
    for(float y:{.01f,.02f,.03f})scan.points.push_back(darkPoint(.30f+.06f*frame,y).points.front());
    auto f=nearFilter(10.+frame*.1);validMask(scan,f);
    EXPECT_EQ(support.apply(scan,f,.5).spatial,frame?4u:0u);
    EXPECT_EQ(f.valid_returns,std::vector<uint8_t>(4,frame?1:0));
  }
}

TEST(NearFieldSupport, RecordedDoorWeakClusterCannotConfirmItselfInOneScan) {
  livox_ros_driver2::msg::CustomMsg scan;
  for(const auto& p:std::vector<std::array<float,4>>{
      {.167f,.204f,.243f,1},{.175f,.210f,.227f,1},
      {.191f,.233f,.262f,2},{.193f,.234f,.245f,1}})
    scan.points.push_back(darkPoint(p[0],p[1],p[2],p[3]).points.front());
  auto f=nearFilter(10.);tf2::Quaternion rotation;rotation.setRPY(M_PI,0.,0.);
  f.sensor_to_base=f.sensor_to_footprint=tf2::Transform(rotation,{0.,0.,1.2654});
  validMask(scan,f);NearFieldSupport support;
  EXPECT_EQ(support.apply(scan,f,.5).rejected,4u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Marking)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing)->width,0u);
  EXPECT_EQ(make_cloud(scan,.2,12.)->width,4u);
  f.motion.stamp=rclcpp::Time(int64_t(10.1e9));validMask(scan,f);
  EXPECT_EQ(support.apply(scan,f,.5).rejected,0u); // Persistent real geometry remains observable.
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
  auto marking=marking_cloud(*labelled,tf2::Transform::getIdentity());EXPECT_EQ(marking->width,0u);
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
  ASSERT_EQ(marking_cloud(*cloud,tf2::Transform::getIdentity())->width,1u);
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
  EXPECT_NEAR(evidence[1]["ground_height_m"].get<double>(),1.3,1e-6);
  EXPECT_EQ(evidence[1]["offset_ns"],0);
}

TEST(LivoxConfidence, RejectedSpecklesDoNotHideAcceptedNearBodyDiagnostics) {
  auto scan=darkPoint(.25,0.,0.,7);scan.points.front().tag=0x02;
  for(int i=0;i<20;++i)scan.points.push_back(scan.points.front());
  for(int i=0;i<6;++i)scan.points.push_back(darkPoint(.40+i*.01,0.,0.,30).points.front());
  auto f=nearFilter(10.);f.sensor_to_base=tf2::Transform(tf2::Quaternion::getIdentity(),{0.,0.,1.3});
  SelfShape shape;shape.link="test_arm";shape.low={-.03,-.03,-.03};shape.high={.03,.03,.03};
  shape.begin=shape.end=tf2::Transform::getIdentity();shape.fixed=true;shape.prepareBounds(.02);
  f.self_shapes={shape};f.self_low=shape.sensor_low;f.self_high=shape.sensor_high;
  validMask(scan,f);const auto evidence=nlohmann::json::parse(near_return_evidence(scan,f));
  EXPECT_EQ(evidence.size(),8u);
  unsigned accepted=0;
  for(const auto& point:evidence) {
    if(point["accepted"].get<bool>())++accepted;
    EXPECT_EQ(point["self_link"],"test_arm");EXPECT_GT(point["self_gap_m"].get<double>(),.1);
  }
  EXPECT_EQ(accepted,4u);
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
  EXPECT_EQ(marking_cloud(*labelled,tf2::Transform::getIdentity())->width,2u);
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
      EXPECT_EQ(marking_cloud(*clearing,tf2::Transform::getIdentity())->width,2u); // External object + chair leg.
    }
  }
}

TEST(ScanMotion, MediumConfidenceNeighboursUseOneDeskewedFrameWhileWalking) {
  auto f=nearFilter(100.);f.scan_duration_ns=100000000;
  tf2::Quaternion q;q.setRPY(.05,-.04,.15);
  f.motion.knots={tf2::Transform(q,{-.06,.01,.015}),tf2::Transform::getIdentity()};
  livox_ros_driver2::msg::CustomMsg scan;
  const auto early=f.motion.at(0.).inverse()*tf2::Vector3(1.,0.,.6);
  livox_ros_driver2::msg::CustomPoint p;p.x=early.x();p.y=early.y();p.z=early.z();p.tag=0x10;
  scan.points.push_back(p);p.x=1.02;p.y=0.;p.z=.6;p.tag=0;p.offset_time=100000000;scan.points.push_back(p);
  EXPECT_EQ(navigation_return_mask(scan,.2,12.)[0],0);
  EXPECT_EQ(navigation_return_mask(scan,.2,12.,100000000,&f),(std::vector<uint8_t>{1,1}));
}

TEST(ScanMotion, RawSensorProximityDuringMotionCannotCorroborateAFalseNeighbour) {
  auto f=nearFilter(100.);f.scan_duration_ns=100000000;
  f.motion.knots={tf2::Transform(tf2::Quaternion::getIdentity(),{-.04,0.,0.}),tf2::Transform::getIdentity()};
  livox_ros_driver2::msg::CustomMsg scan;
  livox_ros_driver2::msg::CustomPoint p;p.x=1.;p.z=.6;p.tag=0x10;scan.points.push_back(p);
  p.x=1.03;p.tag=0;p.offset_time=100000000;scan.points.push_back(p);
  EXPECT_EQ(navigation_return_mask(scan,.2,12.)[0],1);
  EXPECT_EQ(navigation_return_mask(scan,.2,12.,100000000,&f),(std::vector<uint8_t>{0,1}));
}

TEST(ScanMotion, GuardEvidenceUsesTheAlreadyMeasuredOdomPoseAndOriginalReferenceTime) {
  auto f=nearFilter(100.);f.scan_duration_ns=100000000;
  tf2::Quaternion yaw;yaw.setRPY(.07,-.08,.5);
  f.motion.end_in_odom=tf2::Transform(yaw,{4.,-2.,1.3});
  f.motion.knots={tf2::Transform(tf2::Quaternion::getIdentity(),{-.06,.03,.01}),tf2::Transform::getIdentity()};
  livox_ros_driver2::msg::CustomMsg scan;scan.header.frame_id="livox_frame";scan.header.stamp.sec=99;scan.header.stamp.nanosec=900000000;
  const tf2::Vector3 object(1.,.3,.6);
  for(int i=0;i<=10;++i) {
    const auto sensor=f.motion.at(i/10.).inverse()*object;
    livox_ros_driver2::msg::CustomPoint p;p.x=sensor.x();p.y=sensor.y();p.z=sensor.z();p.offset_time=i*10000000;scan.points.push_back(p);
  }
  const auto labelled=make_cloud(scan,.2,12.,&f,NavigationCloud::Clearing);
  const auto guard=marking_cloud(*labelled,f.motion.end_in_odom);
  ASSERT_EQ(guard->width,11u);EXPECT_EQ(guard->header.frame_id,"odom");EXPECT_EQ(guard->header.stamp.sec,100);
  const auto expected=f.motion.end_in_odom*object;
  sensor_msgs::PointCloud2ConstIterator<float> x(*guard,"x"),y(*guard,"y"),z(*guard,"z");
  for(;x!=x.end();++x,++y,++z) {EXPECT_NEAR(*x,expected.x(),1e-6);EXPECT_NEAR(*y,expected.y(),1e-6);EXPECT_NEAR(*z,expected.z(),1e-6);}
}

TEST(ReturnConfidence, BodyEchoCannotConfirmAnExternalAmbiguousReturn) {
  auto filter=nearFilter(10.);
  livox_ros_driver2::msg::CustomMsg scan;
  livox_ros_driver2::msg::CustomPoint weak,body;
  weak.x=.14;weak.y=.20;weak.z=.8;weak.tag=0x10;weak.reflectivity=10;
  body=weak;body.x=.10;body.tag=0;
  scan.points={weak,body};
  EXPECT_EQ(navigation_return_mask(scan,.2,12.,100000000,&filter),
            (std::vector<uint8_t>{0,1}));
  // A nearby genuine external return must still support a thin obstacle.
  scan.points[1].x=.18;
  EXPECT_EQ(navigation_return_mask(scan,.2,12.,100000000,&filter),
            (std::vector<uint8_t>{1,1}));
}

TEST(CloudDelivery, ShortExecutorPausePreservesFreshScansButNeverRefreshesStaleObstacles) {
  rclcpp::init(0,nullptr);
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("navigation_filter",true),
        rclcpp::Parameter("sensor_in_base_translation",std::vector<double>{0.,0.,1.3}),
        rclcpp::Parameter("sensor_in_base_rotation",std::vector<double>{1.,0.,0.,0.,1.,0.,0.,0.,1.})});
    auto converter=std::make_shared<LivoxCloudConverter>(options);
    auto source=std::make_shared<rclcpp::Node>("cloud_delivery_test");
    auto publisher=source->create_publisher<livox_ros_driver2::msg::CustomMsg>("/livox/lidar",rclcpp::QoS(10));
    std::vector<int64_t> received,marked;
    auto raw=source->create_subscription<sensor_msgs::msg::PointCloud2>("/livox/points",
        rclcpp::SensorDataQoS().keep_last(10),[&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){
          received.push_back(rclcpp::Time(m->header.stamp).nanoseconds());});
    auto obstacles=source->create_subscription<sensor_msgs::msg::PointCloud2>("/livox/obstacle_marking_points",
        rclcpp::SensorDataQoS().keep_last(10),[&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){
          marked.push_back(rclcpp::Time(m->header.stamp).nanoseconds());});
    tf2_ros::StaticTransformBroadcaster transforms(source);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id="odom";transform.child_frame_id="livox_frame";
    transform.transform.rotation.w=1.;transform.transform.translation.z=1.3;
    transforms.sendTransform(transform);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(converter);executor.add_node(source);
    const auto spin=[&](int milliseconds) {
      const auto until=std::chrono::steady_clock::now()+std::chrono::milliseconds(milliseconds);
      do {executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}
      while(std::chrono::steady_clock::now()<until);
    };
    for(int i=0;i<100&&publisher->get_subscription_count()!=1;++i)spin(10);
    EXPECT_EQ(publisher->get_subscription_count(),1u);spin(100);
    livox_ros_driver2::msg::CustomMsg scan;scan.header.frame_id="livox_frame";
    for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y) {
      livox_ros_driver2::msg::CustomPoint p;p.x=.15*x;p.y=.15*y;p.z=-1.3;p.reflectivity=20;
      scan.points.push_back(p);
    }
    scan.point_num=scan.points.size();
    const auto now=source->now();std::vector<int64_t> expected;
    // Three scans arrive while this executor is temporarily busy. DDS must
    // retain them; the real converter still checks each measurement's age.
    for(int i=0;i<3;++i) {
      scan.header.stamp=now-rclcpp::Duration::from_seconds(.2-.1*i);
      expected.push_back(rclcpp::Time(scan.header.stamp).nanoseconds());publisher->publish(scan);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    spin(200);
    EXPECT_EQ(received,expected);EXPECT_EQ(marked,expected);
    scan.header.stamp=source->now()-rclcpp::Duration::from_seconds(1.);
    expected.push_back(rclcpp::Time(scan.header.stamp).nanoseconds());publisher->publish(scan);spin(100);
    EXPECT_EQ(received,expected);expected.pop_back();EXPECT_EQ(marked,expected);
  }
  rclcpp::shutdown();
}
