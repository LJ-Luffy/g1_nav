#include <gtest/gtest.h>
#include "../src/navigation_recovery_geometry.hpp"
#include "../src/precision_control.hpp"

using namespace g1_navigation::recovery;

TEST(HeadingHandoff, GaitSwayAtApproachBoundaryDoesNotRestartRotation) {
  g1_navigation::PathHeadingHandoff gate;
  EXPECT_TRUE(gate.allow(1.5, .8, .3, false));
  for (double distance : {.79, .81, .78, .84, .80, .82}) {
    EXPECT_FALSE(gate.allow(distance, .8, .3, false));
  }
  // A genuine detour outside the approach region may face the path again.
  EXPECT_TRUE(gate.allow(1.11, .8, .3, false));
}
TEST(HeadingHandoff, BoundaryCannotInterruptAnAlreadyCommittedTurn) {
  g1_navigation::PathHeadingHandoff gate;
  EXPECT_TRUE(gate.allow(1.5, .8, .3, false));
  EXPECT_TRUE(gate.allow(.84, .8, .3, true));
  EXPECT_TRUE(gate.allow(.79, .8, .3, true));
  EXPECT_TRUE(gate.allow(.76, .8, .3, true));
  EXPECT_FALSE(gate.allow(.78, .8, .3, false));
  EXPECT_FALSE(gate.allow(.83, .8, .3, false));
}
TEST(HeadingHandoff, NewGoalClearsPreviousApproachButReplansDoNot) {
  g1_navigation::PathHeadingHandoff gate;
  EXPECT_FALSE(gate.allow(.3, .8, .3, false));
  EXPECT_FALSE(gate.allow(.95, .8, .3, false));
  gate.reset();
  EXPECT_TRUE(gate.allow(1.5, .8, .3, false));
  EXPECT_FALSE(gate.allow(.2, .8, .3, false));
}
TEST(HeadingHandoff, ShortReturnDoesNotForceTwoOpposingHalfTurns) {
  g1_navigation::PathHeadingHandoff gate;
  EXPECT_FALSE(gate.allow(.84, .8, .3, false));
  EXPECT_FALSE(gate.allow(.82, .8, .3, false));
  EXPECT_FALSE(gate.allow(.79, .8, .3, false));
  gate.reset();
  EXPECT_FALSE(gate.allow(.95, .8, .3, false));
}

TEST(PrecisionArrival, MotionOrPoseExcursionRestartsDwell) {
  g1_navigation::ArrivalWindow w;
  for(int i=0;i<8;++i) EXPECT_FALSE(w.update(true,i*.1,.8));
  EXPECT_FALSE(w.update(false,.8,.8));
  for(int i=0;i<8;++i) EXPECT_FALSE(w.update(true,1.+i*.1,.8));
  EXPECT_TRUE(w.update(true,1.81,.8));
}
TEST(PrecisionArrival, ClockJumpOrObservationGapCannotCompleteArrival) {
  g1_navigation::ArrivalWindow w;
  EXPECT_FALSE(w.update(true,1.,.8));
  EXPECT_FALSE(w.update(true,5.,.8));
  EXPECT_FALSE(w.update(true,0.,.8));
  EXPECT_FALSE(w.update(false,.1,.8));
}
TEST(PrecisionArrival, OriginalGoalCostsLessThanToleranceEdgeAndOvershoot) {
  using g1_navigation::precisionPoseCost;
  EXPECT_EQ(precisionPoseCost(0.,0.,.05,.1),0.);
  EXPECT_GT(precisionPoseCost(.049,0.,.05,.1),precisionPoseCost(.02,0.,.05,.1));
  EXPECT_GT(precisionPoseCost(.07,.12,.05,.1),precisionPoseCost(.049,.08,.05,.1));
  EXPECT_DOUBLE_EQ(precisionPoseCost(.03,-.08,.05,.1),precisionPoseCost(.03,.08,.05,.1));
}

static Grid freeMap() {
  Grid grid;grid.width=100;grid.height=100;grid.resolution=.05;
  grid.cells.assign(10000,0);return grid;
}
static const std::vector<Point> body{{.175,.30},{.175,-.30},{-.175,-.30},{-.175,.30}};

TEST(RecoveryGeometry, StaticGoalInsideWallIsRejected) {
  auto grid=freeMap();grid.cells[grid.index(2.,2.)]=100;
  EXPECT_EQ(goalState(grid,body,2.,2.,0.,.1),GoalState::Occupied);
}
TEST(RecoveryGeometry, UnknownAndOutsideAreDistinct) {
  auto grid=freeMap();grid.cells[grid.index(2.,2.)]=-1;
  EXPECT_EQ(goalState(grid,body,2.,2.,0.,.1),GoalState::Unknown);
  EXPECT_EQ(goalState(grid,body,-.01,2.,0.,.1),GoalState::Outside);
}
TEST(RecoveryGeometry, ActualFootprintMustFit) {
  auto grid=freeMap();
  for(unsigned y=0;y<100;++y)for(unsigned x=0;x<100;++x)
    if(y<37||y>43)grid.cells[y*100+x]=100; // 35 cm corridor vs 60 cm body.
  EXPECT_EQ(goalState(grid,body,2.,2.,0.,.1),GoalState::FootprintBlocked);
}
TEST(RecoveryGeometry, SafeStandWithinArrivalToleranceIsAllowed) {
  auto grid=freeMap();
  for(unsigned y=0;y<100;++y)for(unsigned x=0;x<100;++x)
    if(x<20)grid.cells[y*100+x]=100;
  EXPECT_FALSE(poseFree(grid,body,1.13,2.,0.));
  EXPECT_EQ(goalState(grid,body,1.13,2.,0.,.1),GoalState::Valid);
}
TEST(RecoveryGeometry, OccupiedCellAtBodyEdgeIsNotMissed) {
  auto grid=freeMap();grid.cells[grid.index(2.17,2.)]=100;
  EXPECT_FALSE(poseFree(grid,body,2.,2.,0.));
}
TEST(RecoveryGeometry, SealedStaticWallProvesDisconnection) {
  auto grid=freeMap();for(unsigned y=0;y<100;++y)grid.cells[y*100+50]=100;
  EXPECT_TRUE(staticallySeparated(grid,1.,2.,4.,2.));
}
TEST(RecoveryGeometry, UnknownOpeningDoesNotProvePermanentBlockage) {
  auto grid=freeMap();for(unsigned y=0;y<100;++y)grid.cells[y*100+50]=100;
  grid.cells[40*100+50]=-1;
  EXPECT_FALSE(staticallySeparated(grid,1.,2.,4.,2.));
}
TEST(RecoveryGeometry, LivePersonCannotInvalidateStaticConnectivity) {
  const auto map=freeMap();auto live=map;
  for(unsigned y=0;y<100;++y)live.cells[y*100+50]=100;
  EXPECT_TRUE(staticallySeparated(live,1.,2.,4.,2.));
  EXPECT_FALSE(staticallySeparated(map,1.,2.,4.,2.));
}
TEST(RecoveryGeometry, OccupiedStartDoesNotMisclassifyDestination) {
  auto grid=freeMap();grid.cells[grid.index(1.,2.)]=100;
  EXPECT_FALSE(staticallySeparated(grid,1.,2.,4.,2.));
}
TEST(RecoveryGeometry, RearObstacleBlocksBacktrackSweep) {
  auto grid=freeMap();grid.cells[grid.index(1.70,2.)]=100;
  EXPECT_TRUE(poseFree(grid,body,2.,2.,0.));
  EXPECT_FALSE(poseFree(grid,body,1.8,2.,0.));
}
TEST(RecoveryGeometry, RotatedMapUsesOriginOrientation) {
  auto grid=freeMap();grid.x=10;grid.y=-2;grid.yaw=M_PI_2;
  EXPECT_EQ(grid.index(7.975,.025),40*100+40); // Cell centre, not a floating-point boundary.
  EXPECT_TRUE(poseFree(grid,body,8.,0.,0.));
}
TEST(RecoveryGeometry, InvalidOrOversizedMapIsNotUsable) {
  auto grid=freeMap();grid.cells.pop_back();EXPECT_FALSE(grid.valid());
  grid.width=4000001;grid.height=1;EXPECT_FALSE(grid.valid());
}

TEST(RecoveryGeometry, TransitRejectsDiagonalChairBenchShortcut) {
  auto grid=freeMap();grid.width=240;grid.height=200;grid.cells.assign(48000,0);
  grid.occupied=254;grid.unknown=255;
  for(unsigned y=0;y<grid.height;++y)for(unsigned x=0;x<grid.width;++x) {
    const double wx=(x+.5)*.05,wy=(y+.5)*.05;
    if((wx>=3.75&&wx<=4.25&&wy>=3.55&&wy<=4.05)||
       (wx>=4.5&&wx<=7.5&&wy>=4.4&&wy<=5.6))grid.cells[y*grid.width+x]=254;
  }
  // Captured from the unsuccessful user test: 43 cm corner gap, 60 cm body.
  const std::vector<Point> shortcut{{5.5,3.8},{4.875,3.918},{4.525,4.086},
      {4.325,4.238},{4.025,4.484},{3.5,4.9},{2.9,5.15}};
  EXPECT_FALSE(blockedTransit(grid,body,shortcut).empty());
  const std::vector<Point> detour{{5.5,3.0},{3.1,3.0},{3.1,5.15},{2.9,5.15}};
  EXPECT_TRUE(blockedTransit(grid,body,detour).empty());
}
TEST(RecoveryGeometry, TransitSamplesSparseSegmentsAndUnknownCells) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  const std::vector<Point> path{{1.,2.},{4.,2.}};
  EXPECT_TRUE(blockedTransit(grid,body,path).empty());
  grid.cells[grid.index(2.5,2.)]=255;
  EXPECT_FALSE(blockedTransit(grid,body,path).empty());
}
TEST(RecoveryGeometry, TransitLeavesBoundedGoalAdjustmentToController) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  for(unsigned y=0;y<100;++y)for(unsigned x=0;x<20;++x)grid.cells[y*100+x]=254;
  // Arrival heading turns the short side toward the bench. The transit
  // tangent does not describe this final local motion; do not close the goal.
  const std::vector<Point> path{{3.,2.},{1.25,2.}};
  EXPECT_TRUE(blockedTransit(grid,body,path).empty());
}
