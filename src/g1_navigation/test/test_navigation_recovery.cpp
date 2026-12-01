#include <gtest/gtest.h>
#include "../src/navigation_recovery_geometry.hpp"
#include "../src/precision_control.hpp"
#include "../src/escape_attempts.hpp"

using namespace g1_navigation::recovery;
static Grid freeMap();

TEST(IneffectiveCommand, ReseedsOnceBeforeProgressTimeoutWithoutRepeatingOnReplans) {
  g1_navigation::IneffectiveCommandWindow w;int resets=0;
  for(int k=0;k<61;++k)
    resets+=w.update(10.+k*.1,{.004*std::sin(k),0.,.003*std::sin(k)},
                     {.028,.008,.025},{.004,0.,.002},true);
  EXPECT_EQ(resets,1);
  // Genuine displacement starts a new episode; a new command alone does not.
  EXPECT_FALSE(w.update(16.1,{.04,0.,0.},{.03,0.,0.},{.01,0.,0.},true));
  EXPECT_FALSE(w.used);
}
TEST(IneffectiveCommand, RotationClosingAndMissingSamplesDoNotTriggerReseeding) {
  for(int scenario=0;scenario<4;++scenario) {
    g1_navigation::IneffectiveCommandWindow w;
    for(int k=0;k<50;++k) {
      const double dt=scenario==3?.4:.1;
      EXPECT_FALSE(w.update(10.+k*dt,{0.,0.,scenario==0?k*.02:0.},
          {.03,0.,scenario==0?.2:0.},{scenario==1?.04:0.,0.,scenario==0?.2:0.},scenario!=2));
    }
  }
}

TEST(IneffectiveCommand, NearGoalDetectsRecordedDiagonalRequestBeforeProgressTimeout) {
  g1_navigation::IneffectiveCommandWindow w;
  double stalled_at=-1.;
  for(int i=0;i<50;++i) {
    const std::array<double,3> pose{.114+.004*std::sin(i),-5.027,-.383};
    if (w.update(i*.1,pose,{.067,.078,.071},{.005,0.,.001},true,true)) {
      EXPECT_LT(stalled_at,0.);
      stalled_at=i*.1;
    }
  }
  EXPECT_GE(stalled_at,2.);
  EXPECT_LT(stalled_at,2.3);
}

TEST(IneffectiveCommand, RealTurnExitRecognizesTheRecordedNonzeroRequestWithoutMotion) {
  g1_navigation::IneffectiveCommandWindow window;
  int resumes=0;
  for (int i=0;i<25;++i)
    resumes+=window.update(100.+i*.1,{.44,-3.65,1.296},{.073,.019,.042},{.003,0.,0.},
                           true,false,.10,1.);
  EXPECT_EQ(resumes,1);
  window.reset();
  for (int i=0;i<25;++i)
    EXPECT_FALSE(window.update(200.+i*.1,{.44,-3.65,1.296},{0.,0.,0.},{0.,0.,0.},
                               true,false,.10,1.));
}

TEST(RouteCentering, BothDirectionsTakeTheMiddleOfANarrowOpening) {
  Grid grid;grid.width=100;grid.height=60;grid.resolution=.05;grid.x=0.;grid.y=-1.5;
  grid.cells.assign(grid.width*grid.height,0);
  for (int y=0;y<60;++y) for (int x=25;x<65;++x) {
    const double center=-1.5+(y+.5)*.05;
    if (std::abs(center)>.5)grid.cells[y*100+x]=65;
  }
  std::vector<Point> path;
  for (int i=0;i<85;++i)path.emplace_back(.4+.05*i,.16);
  const auto forward=centeredTransit(grid,path);
  auto reverse=path;std::reverse(reverse.begin(),reverse.end());
  reverse=centeredTransit(grid,reverse);std::reverse(reverse.begin(),reverse.end());
  EXPECT_EQ(forward.front(),path.front());EXPECT_EQ(forward.back(),path.back());
  EXPECT_NEAR(forward[42].second,0.,.024);EXPECT_NEAR(reverse[42].second,0.,.024);
  const std::vector<Point> body{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  EXPECT_TRUE(blockedTransit(grid,body,forward).empty());
  EXPECT_TRUE(blockedTransit(grid,body,reverse).empty());
  for(auto& point:path)point.second=.25;
  EXPECT_FALSE(blockedTransit(grid,body,path).empty());
  EXPECT_TRUE(blockedTransit(grid,body,centeredTransit(grid,path)).empty());
}

TEST(EscapeAttempts, TransientPoseFailureDoesNotSpendAGeometricallyFreeDirection) {
  EscapeAttempts budget;
  EXPECT_TRUE(budget.available(2,10.));
  budget.finish(2,true,10.);
  EXPECT_EQ(budget.spent,0u);EXPECT_FALSE(budget.available(2,11.99));
  EXPECT_TRUE(budget.available(2,12.));EXPECT_TRUE(budget.available(3,10.));
  budget.finish(2,false,12.);
  EXPECT_FALSE(budget.available(2,1000.));EXPECT_EQ(budget.spent,4u);
}
TEST(EscapeAttempts, RepeatedExitsCannotRenewTheirOwnEpisodeBudget) {
  EscapeAttempts budget;
  for(unsigned i=0;i<3;++i) {
    ASSERT_TRUE(budget.begin());
    if(i==1)budget.finish(2,true,10.+i*3);
    else budget.complete(2);
  }
  EXPECT_FALSE(budget.begin());EXPECT_EQ(budget.started,3u);
  budget.complete(2);
  for(unsigned sector=0;sector<8;++sector)EXPECT_FALSE(budget.available(sector,1000.));
  // The supervisor replaces the budget only on a new task or measured
  // following displacement > 0.6 m, excluding the escape displacement.
  budget={};EXPECT_TRUE(budget.begin());EXPECT_EQ(budget.started,1u);
}
TEST(EscapeAttempts, RepeatedTemporaryFailuresCoolDownWithoutPermanentLockout) {
  EscapeAttempts budget;
  for(unsigned i=0;i<3;++i) {
    EXPECT_TRUE(budget.available(1,10.+3*i));budget.finish(1,true,10.+3*i);
  }
  EXPECT_TRUE(budget.available(1,1000.));EXPECT_EQ(budget.exhausted(),0u);
  EXPECT_EQ(budget.spent,0u);EXPECT_TRUE(budget.available(0,1000.));
  budget={};EXPECT_TRUE(budget.available(1,1000.));
}
TEST(EscapeAttempts, SuccessfulShortExitDoesNotSpendTheOnlyOpenDirection) {
  EscapeAttempts budget;budget.finish(6,true,10.);
  EXPECT_FALSE(budget.available(6,11.));
  budget.complete(6);
  EXPECT_TRUE(budget.available(6,11.));EXPECT_EQ(budget.spent,0u);
  EXPECT_EQ(budget.transient[6],0u);
}
TEST(EscapeAttempts, RecordedStallKeepsPoseFailureDirectionsAndSpendsRealStops) {
  EscapeAttempts budget;
  // Cabinet log: sectors 2 and 1 failed TF, 3 made no progress, 4 and 0
  // were stopped by raw-point protection. The old approval mask was 31.
  budget.finish(2,true,10.);budget.finish(3,false,11.);
  budget.finish(1,true,12.);budget.finish(4,false,13.);budget.finish(0,false,14.);
  EXPECT_TRUE(budget.available(1,20.));EXPECT_TRUE(budget.available(2,20.));
  EXPECT_EQ(budget.exhausted(),25u);
  EXPECT_FALSE(budget.available(0,20.));EXPECT_FALSE(budget.available(3,20.));
}
TEST(EscapeAttempts, InvalidSectorAndTimeCannotAuthorizeRetries) {
  EscapeAttempts budget;
  EXPECT_FALSE(budget.available(8,10.));
  EXPECT_FALSE(budget.available(0,std::numeric_limits<double>::quiet_NaN()));
  budget.finish(0,true,std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(budget.available(0,1000.));
}

TEST(ClosingProgress, FinalPoseOscillationCannotKeepRefreshingTheDeadline) {
  EscapeProgress progress;
  EXPECT_TRUE(progress.update(.07,0.,12.));
  EXPECT_TRUE(progress.update(.04,1.,12.));
  for(int i=2;i<=12;++i)EXPECT_TRUE(progress.update(i%2?.08:.04,i,12.));
  EXPECT_FALSE(progress.update(.04,13.01,12.));
}

TEST(ClosingProgress, GenuineFinalTurnAndTranslationKeepTheirProgressTime) {
  EscapeProgress progress;
  for(int i=0;i<=20;++i) {
    const double yaw=2.-.1*i;
    EXPECT_TRUE(progress.update(std::hypot(.14,.33*yaw),i,12.));
  }
  for(int i=1;i<=10;++i)EXPECT_TRUE(progress.update(.14-.01*i,20.+i,12.));
}

TEST(PoseCorrectionSweep, MeasuredStoppingMotionCannotBeIgnoredByAZeroRequest) {
  const std::array<double,3> start{0.,0.,0.},zero{0.,0.,0.},acc{.5,.4,.5};
  const auto wall=[](double x,double,double){return x<.09;};
  EXPECT_FALSE(g1_navigation::poseCorrectionSweepFree(start,{.3,0.,0.},zero,acc,.1,.025,wall));
  EXPECT_TRUE(g1_navigation::poseCorrectionSweepFree(start,{.05,0.,0.},zero,acc,.1,.025,wall));
}
TEST(PoseCorrectionSweep, FullAngularStoppingSweepAndUnknownSpaceAreChecked) {
  const std::array<double,3> start{0.,0.,0.},zero{0.,0.,0.},acc{.5,.4,.5};
  EXPECT_FALSE(g1_navigation::poseCorrectionSweepFree(start,{0.,0.,.3},zero,acc,.1,.025,
      [](double,double,double yaw){return yaw<.10;}));
  EXPECT_FALSE(g1_navigation::poseCorrectionSweepFree(start,zero,zero,acc,.1,.025,
      [](double,double,double){return false;}));
  EXPECT_FALSE(g1_navigation::poseCorrectionSweepFree(start,
      {std::numeric_limits<double>::quiet_NaN(),0.,0.},zero,acc,.1,.025,
      [](double,double,double){return true;}));
}

TEST(EscapeProgress, CommandsAndMillimetreNoiseCannotHideANonrespondingRobot) {
  EscapeProgress progress;
  EXPECT_TRUE(progress.update(.2,10.));
  for(int i=1;i<=40;++i)EXPECT_TRUE(progress.update(.2+.002*std::sin(i),10.+i*.1));
  EXPECT_FALSE(progress.update(.198,14.1));
}
TEST(EscapeProgress, MovementAwayAndBackDoesNotCountAsClosingTowardTheExit) {
  EscapeProgress progress;
  EXPECT_TRUE(progress.update(.2,10.));EXPECT_TRUE(progress.update(.23,11.));
  EXPECT_TRUE(progress.update(.2,12.1));
  EXPECT_FALSE(progress.update(.2,14.1));
}
TEST(EscapeProgress, StartupWeightTransferMayPrecedeActualProgress) {
  EscapeProgress progress;
  EXPECT_TRUE(progress.update(.2,10.));EXPECT_TRUE(progress.update(.225,11.));
  EXPECT_TRUE(progress.update(.205,12.3));EXPECT_TRUE(progress.update(.18,13.));
  EXPECT_TRUE(progress.update(.17,15.));
}
TEST(EscapeProgress, SlowRealProgressIsAllowedAndClockErrorsFailClosed) {
  EscapeProgress progress;
  for(int i=0;i<=14;++i)EXPECT_TRUE(progress.update(.2-i*.012,10.+i*.5));
  EXPECT_FALSE(progress.update(.02,9.));
  EXPECT_FALSE(progress.update(std::numeric_limits<double>::quiet_NaN(),18.));
}

TEST(RecoveryGeometry, FinalPoseAdjustmentDoesNotStartALargerTranslationEscape) {
  EXPECT_FALSE(translationRecoveryNeeded(.082,.05));
  EXPECT_FALSE(translationRecoveryNeeded(.149,.05));
  EXPECT_TRUE(translationRecoveryNeeded(.30,.05));
  EXPECT_FALSE(translationRecoveryNeeded(.30,.20));
  EXPECT_FALSE(translationRecoveryNeeded(std::numeric_limits<double>::quiet_NaN(),.05));
  EXPECT_TRUE(translationRecoveryNeeded(.115,.05,true));
  EXPECT_FALSE(translationRecoveryNeeded(.025,.05));
  EXPECT_TRUE(translationRecoveryNeeded(.025,.05,true));
}

TEST(EscapeGeometry, ClippedBoundaryIsOnlyACandidateForMandatoryRawPointChecks) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;grid.x=grid.y=-2.48;
  const std::vector<Point> body{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.175,.3},{.175,-.3},{-.175,-.3},{-.175,.3}};
  grid.cells[grid.index(0.,.269)]=254;
  EXPECT_FALSE(escapePathFree(grid,body,padded,0.,0.,0.,0.,-.3));
  EXPECT_TRUE(escapePathFree(grid,body,padded,0.,0.,0.,0.,-.3,0.,nullptr,true));
  EXPECT_FALSE(escapePathFree(grid,body,padded,0.,0.,0.,0.,.3,0.,nullptr,true));
  grid.cells[grid.index(0.,-.3)]=255;
  EXPECT_FALSE(escapePathFree(grid,body,padded,0.,0.,0.,0.,-.3,0.,nullptr,true));
}

TEST(EscapeGeometry, RecordedRightFrontPointsExplainARasterStartVetoWithoutBodyContact) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  const double x=4.2414,y=2.9192,yaw=-.9202,c=std::cos(yaw),s=std::sin(yaw);
  const std::vector<Point> body{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.175,.3},{.175,-.3},{-.175,-.3},{-.175,.3}};
  // Recorded near points, not a reconstruction of the entire scene.
  for(const auto& p:std::vector<Point>{{.132,-.187},{.192,-.265},{.192,-.272},
      {.204,-.286},{.207,-.288},{.214,-.296},{.216,-.303},{.216,-.305}}) {
    EXPECT_GT(pointClearance(body,p.first,p.second),.015);
    grid.cells[grid.index(x+c*p.first-s*p.second,y+s*p.first+c*p.second)]=254;
  }
  const double dx=c*(-.2/std::sqrt(2.))-s*(.2/std::sqrt(2.));
  const double dy=s*(-.2/std::sqrt(2.))+c*(.2/std::sqrt(2.));
  EXPECT_FALSE(escapePathFree(grid,body,padded,x,y,yaw,dx,dy));
  EXPECT_TRUE(escapePathFree(grid,body,padded,x,y,yaw,dx,dy,0.,nullptr,true));
  EXPECT_FALSE(escapePathFree(grid,body,padded,x,y,yaw,-dx,-dy,0.,nullptr,true));
}

TEST(StuckEvidence, TransientPlannerFailureMustRetryBeforeEscape) {
  StuckEvidence s;s.observe(1.,2.,0.,0.);++s.failures;
  EXPECT_FALSE(s.needsRecovery(.6));EXPECT_FALSE(s.needsRecovery(6.));
  ++s.failures;EXPECT_FALSE(s.needsRecovery(5.9));EXPECT_TRUE(s.needsRecovery(6.));
  EXPECT_FALSE(s.needsRecovery(6.,10.)); // Follow the configured progress window.
  s.observe(1.01,2.,0.,6.1);EXPECT_TRUE(s.needsRecovery(6.1)); // Small odom noise.
  s.observe(1.06,2.,0.,6.2);EXPECT_FALSE(s.needsRecovery(10.)); // Actual progress.
  s.failures=2;s.observe(1.06,2.,.16,6.3);EXPECT_FALSE(s.needsRecovery(20.));
  s.failures=2;s.observe(1.06,2.,.16,1.);EXPECT_FALSE(s.needsRecovery(1.));
}

TEST(StuckEvidence, RepeatedYawStallMayRecoverInsidePositionTolerance) {
  StuckEvidence s;s.observe(3.41,.92,.38,0.);s.failures=3;
  EXPECT_FALSE(translationRecoveryNeeded(.03,.05,s.needsRecovery(11.9,12.)));
  EXPECT_TRUE(translationRecoveryNeeded(.03,.05,s.needsRecovery(12.,12.)));
  // Ongoing alignment remains progress and must suppress the same recovery.
  s.observe(3.41,.92,.54,12.1);
  EXPECT_FALSE(translationRecoveryNeeded(.03,.05,s.needsRecovery(12.1,12.)));
}

TEST(StuckEvidence, ConfirmedBlockedStandUsesCheckedEscapeAfterFirstFailure) {
  StuckEvidence s;s.observe(2.,2.,0.,0.);
  EXPECT_FALSE(s.needsRecovery(0.,6.,true));
  s.failures=1;
  EXPECT_FALSE(s.needsRecovery(1.,6.,false));
  EXPECT_TRUE(s.needsRecovery(1.,6.,true));
  ++s.failures;
  EXPECT_FALSE(s.needsRecovery(2.,6.,false));
  EXPECT_TRUE(s.needsRecovery(2.,6.,true));
  // Even beside a wall, actual progress clears the failed-attempt evidence.
  s.observe(2.06,2.,0.,2.1);
  EXPECT_FALSE(s.needsRecovery(2.1,6.,true));
}

TEST(StuckEvidence, StanceSwayAndYawReversalsDoNotHideAStall) {
  StuckEvidence s;s.observe(0.,0.,0.,0.);s.failures=2;
  for(int i=1;i<=70;++i)s.observe(i%2?.02:-.02,0.,i%2?.08:-.08,.1*i);
  EXPECT_TRUE(s.needsRecovery(7.));
}

TEST(EscapeGeometry, DoNotApproachAnObstacleBeforeReachingAClearEndpoint) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  const std::vector<Point> body{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.175,.3},{.175,-.3},{-.175,-.3},{-.175,.3}};
  grid.cells[46*grid.width+43]=254; // Outside body, at planning margin corner.
  ASSERT_TRUE(poseFree(grid,body,2.,2.,0.));
  EXPECT_TRUE(escapePathFree(grid,body,padded,2.,2.,0.,0.,-.20));
  // The final position would be clear, but it first presses further into the
  // top-right obstacle's padding. It must not be accepted as an exit.
  std::string reason;
  EXPECT_FALSE(escapePathFree(grid,body,padded,2.,2.,0.,-.30,.10,0.,&reason));
  EXPECT_EQ(reason,"padding_approach");
}

TEST(EscapeGeometry, DifferentLengthsOfTheSameWorldDirectionShareOneAttempt) {
  EXPECT_EQ(escapeSector(.2,0),escapeSector(.3,0));
  EXPECT_EQ(escapeSector(-.2,-.2),escapeSector(-.3,-.3));
  unsigned mask=0;
  for(double a:{0.,M_PI/4,M_PI/2,3*M_PI/4,M_PI,-3*M_PI/4,-M_PI/2,-M_PI/4})
    mask|=1u<<escapeSector(std::cos(a),std::sin(a));
  EXPECT_EQ(mask,255u);
}
TEST(EscapeGeometry, ALongerCheckedExitCanClearTheEndOfTwoCloseObstacles) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  for(int x=34;x<46;++x) {
    grid.cells[45*grid.width+x]=254; // y=2.25..2.30
    grid.cells[34*grid.width+x]=254; // y=1.70..1.75
  }
  const std::vector<Point> physical{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> planning{{.175,.3},{.175,-.3},{-.175,-.3},{-.175,.3}};
  const auto choices=escapeCandidates(grid,physical,planning,2.,2.,0.,{3.,2.});
  ASSERT_FALSE(choices.empty());
  EXPECT_GT(std::hypot(choices.front().dx,choices.front().dy),.3);
  EXPECT_LE(std::hypot(choices.front().dx,choices.front().dy),escapeMaxDistance+1e-9);
  EXPECT_TRUE(poseFree(grid,planning,2.+choices.front().dx,2.+choices.front().dy,0.));
}

TEST(EscapeGeometry, TenCentimetreExitFitsWhenLongerTranslationsHitTheOppositeWall) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  for(unsigned y=0;y<grid.height;++y) {
    grid.cells[y*grid.width+33]=254; // Rear wall: x=1.65..1.70.
    grid.cells[y*grid.width+43]=254; // Front wall: x=2.15..2.20.
  }
  const std::vector<Point> body{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.175,.3},{.175,-.3},{-.175,-.3},{-.175,.3}};
  EXPECT_TRUE(escapePathFree(grid,body,padded,2.,2.,0.,-.10,0.,0.,nullptr,true));
  EXPECT_FALSE(escapePathFree(grid,body,padded,2.,2.,0.,-.20,0.,0.,nullptr,true));
  const auto choices=escapeCandidates(grid,body,padded,2.,2.,0.,{3.,2.});
  ASSERT_FALSE(choices.empty());
  EXPECT_NEAR(std::hypot(choices.front().dx,choices.front().dy),.10,1e-9);
  EXPECT_LT(choices.front().dx,0.);
}

TEST(EscapeGeometry, OpenRetreatUsesAQuarterMetreInsteadOfTheFirstTenCentimetres) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  for(unsigned y=0;y<grid.height;++y)grid.cells[y*grid.width+43]=254;
  const std::vector<Point> body{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  const auto choices=escapeCandidates(grid,body,padded,2.,2.,0.,{3.,2.});
  ASSERT_FALSE(choices.empty());
  EXPECT_NEAR(std::hypot(choices.front().dx,choices.front().dy),.25,1e-9);
  EXPECT_LT(choices.front().dx,0.);
  EXPECT_TRUE(escapePathFree(grid,body,padded,2.,2.,0.,choices.front().dx,choices.front().dy,0.,nullptr,true));
}

TEST(EscapeGeometry, FinalHeadingEntryOutranksShortMovesThatOnlyFaceTheGoal) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  for(unsigned y=38;y<76;++y) {
    grid.cells[y*grid.width+33]=254;
    grid.cells[y*grid.width+46]=254;
  }
  const std::vector<Point> body{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  const Point goal{2.,3.};
  const auto old=escapeCandidates(grid,body,padded,2.,2.,M_PI_2,goal);
  ASSERT_FALSE(old.empty());
  EXPECT_NEAR(std::hypot(old.front().dx,old.front().dy),.25,1e-6);
  EXPECT_FALSE(turnFree(grid,padded,2.,1.9,M_PI_2,0.)); // A 10 cm retreat is still too short.
  const auto choices=escapeCandidates(grid,body,padded,2.,2.,M_PI_2,goal,nullptr,0.);
  ASSERT_FALSE(choices.empty());const auto c=choices.front();
  EXPECT_GT(std::hypot(c.dx,c.dy),.1);EXPECT_LT(c.dy,-.1);
  EXPECT_TRUE(escapePathFree(grid,body,padded,2.,2.,M_PI_2,c.dx,c.dy,0.,nullptr,true));
  EXPECT_TRUE(turnFree(grid,padded,2.+c.dx,2.+c.dy,M_PI_2,0.));
  EXPECT_TRUE(translationFree(grid,padded,{2.+c.dx,2.+c.dy},goal,0.));
}

TEST(RecoveryGeometry, FinalHeadingConnectionChecksInteriorObstaclesAndUnknownCells) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  const std::vector<Point> body{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  EXPECT_TRUE(translationFree(grid,body,{1.,2.},{2.,2.},M_PI_2));
  for(int cost:{254,255}) {
    grid.cells[grid.index(1.5,2.)]=cost;
    EXPECT_TRUE(poseFree(grid,body,1.,2.,M_PI_2));
    EXPECT_TRUE(poseFree(grid,body,2.,2.,M_PI_2));
    EXPECT_FALSE(translationFree(grid,body,{1.,2.},{2.,2.},M_PI_2));
  }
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
TEST(CruisePreference, ClearStraightTransitOnlyAndContinuousBoundaries) {
  using g1_navigation::cruisePreferenceScale;
  EXPECT_DOUBLE_EQ(cruisePreferenceScale(.8,0.,0.,2.),1.);
  EXPECT_DOUBLE_EQ(cruisePreferenceScale(.4,0.,0.,2.),0.);
  EXPECT_DOUBLE_EQ(cruisePreferenceScale(.8,.26,0.,2.),0.);
  EXPECT_DOUBLE_EQ(cruisePreferenceScale(.8,0.,.35,2.),0.);
  EXPECT_DOUBLE_EQ(cruisePreferenceScale(.8,0.,0.,.8),0.);
  EXPECT_GT(cruisePreferenceScale(.6,0.,0.,2.),0.);
  EXPECT_LT(cruisePreferenceScale(.6,0.,0.,2.),1.);
  EXPECT_NEAR(cruisePreferenceScale(.40001,0.,0.,2.),0.,1e-8);
}
TEST(CruisePreference, SignedProgressDoesNotRewardSidewaysOrReverseSpeed) {
  using g1_navigation::cruiseShortfall;
  EXPECT_DOUBLE_EQ(cruiseShortfall(.35,.35),0.);
  EXPECT_DOUBLE_EQ(cruiseShortfall(.5,.35),0.);
  EXPECT_LT(cruiseShortfall(.3,.35),cruiseShortfall(.12,.35));
  EXPECT_DOUBLE_EQ(cruiseShortfall(0.,.35),1.);
  EXPECT_DOUBLE_EQ(cruiseShortfall(-.3,.35),1.);
  EXPECT_DOUBLE_EQ(cruiseShortfall(0.,0.),0.);
}
TEST(CruisePreference, StartupAndSteeringDoNotReceiveCruisePressure) {
  using g1_navigation::steadyCruiseScale;
  EXPECT_DOUBLE_EQ(steadyCruiseScale(0.,0.,.35),0.);
  EXPECT_DOUBLE_EQ(steadyCruiseScale(-.3,0.,.35),0.);
  EXPECT_DOUBLE_EQ(steadyCruiseScale(.3,.15,.35),0.);
  EXPECT_DOUBLE_EQ(steadyCruiseScale(.3,-.15,.35),0.);
  EXPECT_DOUBLE_EQ(steadyCruiseScale(.3,0.,.35),1.);
  EXPECT_GT(steadyCruiseScale(.2,0.,.35),0.);
  EXPECT_LT(steadyCruiseScale(.2,0.,.35),1.);
}

static Grid freeMap() {
  Grid grid;grid.width=100;grid.height=100;grid.resolution=.05;
  grid.cells.assign(10000,0);return grid;
}
static const std::vector<Point> body{{.175,.30},{.175,-.30},{-.175,-.30},{-.175,.30}};
static const std::vector<Point> actualBody{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};

TEST(EscapeGeometry, CapturedParallelWallNeedsAnExitThatCanTurnBackTowardTheGoal) {
  auto grid=freeMap();grid.x=grid.y=-2.;grid.occupied=254;grid.unknown=255;
  for(unsigned iy=0;iy<grid.height;++iy)for(unsigned ix=0;ix<grid.width;++ix)
    if(grid.y+iy*grid.resolution>=.2-1e-8)grid.cells[iy*grid.width+ix]=254;
  const std::vector<Point> padded{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  const double yaw=1.85;
  const double dx=.1*std::cos(yaw+M_PI),dy=.1*std::sin(yaw+M_PI);
  ASSERT_TRUE(escapePathFree(grid,actualBody,padded,0.,0.,yaw,dx,dy,0.,nullptr,true));
  EXPECT_FALSE(turnFree(grid,padded,dx,dy,yaw,std::atan2(-dy,.3-dx)));
  const auto selected=selectEscape(grid,actualBody,padded,0.,0.,yaw,{.3,0.});
  ASSERT_TRUE(selected);
  EXPECT_NEAR(std::hypot(selected->dx,selected->dy),.25,1e-8);
  EXPECT_TRUE(turnFree(grid,padded,selected->dx,selected->dy,yaw,
      std::atan2(-selected->dy,.3-selected->dx)));
}

TEST(EscapeGeometry, CapturedChairPaddingOverlapCanLeaveWithoutHistory) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  grid.cells[grid.index(1.775,2.025)]=254;
  const double x=1.486,y=2.188,yaw=-1.535;
  EXPECT_TRUE(poseFree(grid,actualBody,x,y,yaw));EXPECT_FALSE(poseFree(grid,body,x,y,yaw));
  const auto escape=selectEscape(grid,actualBody,body,x,y,yaw,{1.43,1.14});
  ASSERT_TRUE(escape);EXPECT_TRUE(escapePathFree(grid,actualBody,body,x,y,yaw,escape->dx,escape->dy));
  EXPECT_TRUE(poseFree(grid,body,x+escape->dx,y+escape->dy,yaw));
}
TEST(EscapeGeometry, CurrentFreeSideIsAvailableEvenWhenForwardAndReverseAreBlocked) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  grid.cells[grid.index(2.175,2.275)]=254;grid.cells[grid.index(1.775,1.975)]=254;
  const auto escape=selectEscape(grid,actualBody,body,2.,2.,0.,{2.,1.});
  ASSERT_TRUE(escape);EXPECT_LT(escape->dy,-.05);
  EXPECT_GE(std::hypot(escape->dx,escape->dy),escapeMinDistance-1e-9);
  EXPECT_TRUE(poseFree(grid,body,2.+escape->dx,2.+escape->dy,0.));
}
TEST(EscapeGeometry, OccupiedRasterRequiresRawPreflightAndUnknownNeverPermitsEscape) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  grid.cells[grid.index(2.,2.)]=254;
  EXPECT_TRUE(selectEscape(grid,actualBody,body,2.,2.,0.,{1.,2.}));
  EXPECT_FALSE(escapePathFree(grid,actualBody,body,2.,2.,0.,-.2,0.));
  grid.cells[grid.index(2.,2.)]=0;grid.cells[grid.index(2.175,2.275)]=255;
  EXPECT_FALSE(selectEscape(grid,actualBody,body,2.,2.,0.,{1.,2.}));
}
TEST(EscapeGeometry, NoRoomMeansWaitRatherThanInventingFreeSpace) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  for(unsigned y=0;y<grid.height;++y)for(unsigned x=0;x<grid.width;++x)
    if(x<37||x>42||y<34||y>45)grid.cells[y*grid.width+x]=254;
  ASSERT_TRUE(poseFree(grid,actualBody,2.,2.,0.));
  EXPECT_FALSE(selectEscape(grid,actualBody,body,2.,2.,0.,{1.,2.}));
}
TEST(EscapeGeometry, MotionCannotHitActualBodyOrEnterANewObstacle) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  grid.cells[grid.index(2.175,2.275)]=254;
  EXPECT_FALSE(escapePathFree(grid,actualBody,body,2.,2.,0.,.2,0.));
  EXPECT_TRUE(escapePathFree(grid,actualBody,body,2.,2.,0.,-.2,0.));
  grid.cells[grid.index(1.775,2.)]=254;
  EXPECT_FALSE(escapePathFree(grid,actualBody,body,2.,2.,0.,-.2,0.));
}
TEST(EscapeGeometry, DistantBlockageDoesNotTriggerUnnecessaryShuffling) {
  auto grid=freeMap();grid.cells[grid.index(4.,2.)]=100;
  EXPECT_FALSE(selectEscape(grid,actualBody,body,2.,2.,0.,{4.5,2.}));
  std::string reason;
  EXPECT_TRUE(escapeCandidates(grid,actualBody,body,2.,2.,0.,{4.5,2.},&reason).empty());
  EXPECT_EQ(reason,"clear_start");
  std::fill(grid.cells.begin(),grid.cells.end(),100);
  EXPECT_TRUE(escapeCandidates(grid,actualBody,body,2.,2.,0.,{4.5,2.},&reason).empty());
  EXPECT_EQ(reason,"no_safe_sweep");
  grid.cells[grid.index(2.,2.)]=grid.unknown;
  EXPECT_TRUE(escapeCandidates(grid,actualBody,body,2.,2.,0.,{4.5,2.},&reason).empty());
  EXPECT_EQ(reason,"unknown_start");
}
TEST(EscapeGeometry, HeadingCorrectionMustFitItsFullSweptEnvelope) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  grid.cells[grid.index(2.175,1.775)]=254;
  EXPECT_TRUE(escapePathFree(grid,actualBody,body,2.02,2.,0.,-.2,0.));
  // At x=2.02, rotating the lower-front BODY corner reaches this cell.
  EXPECT_FALSE(escapePathFree(grid,actualBody,body,2.02,2.,0.,-.2,0.,.15));
}
TEST(EscapeGeometry, RasterPaddingAreaIsNotMistakenForPhysicalApproach) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  grid.cells[grid.index(2.175,2.325)]=254;
  const double area=contacts(grid,body,2.,2.001,0.).area;
  EXPECT_GT(contacts(grid,body,1.99,2.002,0.).area,area);
  // The existing padding clips more of a cell while the physical body moves
  // backwards away from its corner. Raw-point admission is checked separately.
  EXPECT_TRUE(escapePathFree(grid,actualBody,body,2.,2.001,0.,-.3,.03));
  EXPECT_TRUE(poseFree(grid,body,1.7,2.031,0.));
}
TEST(SensorInterruption, BriefLossRetainsActionButPersistentLossMustCancel) {
  SensorInterruption pause;
  EXPECT_TRUE(pause.retain(false,true,1.));EXPECT_TRUE(pause.retain(false,true,1.2));
  EXPECT_FALSE(pause.retain(false,true,1.26));
  EXPECT_FALSE(pause.retain(true,true,1.3));EXPECT_TRUE(pause.retain(false,true,2.));
  EXPECT_FALSE(pause.retain(false,false,2.1));
}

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
TEST(RecoveryGeometry, NarrowValidPartOfArrivalCircleMustNotBeRejected) {
  Grid grid;grid.width=16;grid.height=16;grid.resolution=.05;grid.x=grid.y=0.;
  grid.occupied=100;grid.unknown=-1;grid.cells.assign(256,0);
  for(unsigned y=0;y<6;++y)for(unsigned x=0;x<16;++x)grid.cells[y*16+x]=100;
  for(unsigned x:{4u,13u,14u})grid.cells[6*16+x]=100;
  const std::vector<Point> physical{{-.1,-.225},{.1,-.225},{.1,.225},{-.1,.225}};
  const double x=.43363297794,y=.42551695228,yaw=1.721901;
  EXPECT_FALSE(poseFree(grid,physical,x,y,yaw));
  EXPECT_TRUE(poseFree(grid,physical,x+.035,y+.01,yaw));
  EXPECT_EQ(goalState(grid,physical,x,y,yaw,.05),GoalState::Valid);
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

TEST(RecoveryGeometry, AnUnusableDepartureCannotHideInsideTheFirstHalfMetre) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  grid.cells[grid.index(2.25,2.1)]=254;
  const std::vector<Point> route{{2.,2.},{4.,2.}};
  EXPECT_FALSE(blockedTransit(grid,body,route).empty());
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

TEST(RecoveryGeometry, TransitRejectsASidewaysOnlyShortcut) {
  auto grid=freeMap();grid.occupied=254;grid.unknown=255;
  for(unsigned y=0;y<grid.height;++y)for(unsigned x=0;x<grid.width;++x)
    if((y+.5)*grid.resolution<1.75||(y+.5)*grid.resolution>2.25)grid.cells[y*grid.width+x]=254;
  ASSERT_FALSE(poseFree(grid,body,2.,2.,0.));ASSERT_TRUE(poseFree(grid,body,2.,2.,M_PI_2));
  EXPECT_FALSE(blockedTransit(grid,body,{{1.,2.},{4.,2.}}).empty());
  for(unsigned y=0;y<grid.height;++y)for(unsigned x=0;x<grid.width;++x)
    if((y+.5)*grid.resolution<1.85||(y+.5)*grid.resolution>2.15)grid.cells[y*grid.width+x]=254;
  EXPECT_FALSE(blockedTransit(grid,body,{{1.,2.},{4.,2.}}).empty());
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

TEST(RecoveryGeometry, GoalStandReturnsNearestFitRatherThanOnlyAcceptingNearbySpace) {
  auto grid=freeMap();
  for(unsigned y=0;y<100;++y)for(unsigned x=55;x<100;++x)grid.cells[y*100+x]=100;
  const double x=2.48,y=2.,yaw=M_PI_2;
  const auto stand=goalStand(grid,body,x,y,yaw,.05);
  ASSERT_TRUE(stand);
  EXPECT_TRUE(poseFree(grid,body,stand->first,stand->second,yaw));
  EXPECT_LT(stand->first,x);
  EXPECT_LE(std::hypot(stand->first-x,stand->second-y),.05);
  EXPECT_NEAR(stand->second,y,1e-9);
}

TEST(RecoveryGeometry, FreeOriginalStandIsNeverMoved) {
  const auto grid=freeMap();const auto stand=goalStand(grid,body,2.,2.,0.,.05);
  ASSERT_TRUE(stand);EXPECT_DOUBLE_EQ(stand->first,2.);EXPECT_DOUBLE_EQ(stand->second,2.);
}

TEST(RecoveryGeometry, NearBenchDepartureTranslatesBeforeItsBlockedTurn) {
  auto grid=freeMap();
  for(unsigned y=46;y<100;++y)for(unsigned x=0;x<100;++x)grid.cells[y*100+x]=100;
  const std::vector<Point> footprint{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  ASSERT_TRUE(poseFree(grid,footprint,2.,2.1,M_PI_2));
  ASSERT_FALSE(turnFree(grid,footprint,2.,2.1,M_PI_2,0.));
  const auto stand=departureStand(grid,footprint,2.,2.1,M_PI_2,0.);
  EXPECT_LT(stand.second,2.1);
  EXPECT_LE(std::hypot(stand.first-2.,stand.second-2.1),.5);
  EXPECT_TRUE(turnFree(grid,footprint,stand.first,stand.second,M_PI_2,0.));
}

TEST(RecoveryGeometry, DepartureExitsPlanningMarginWithThePhysicalBodyClear) {
  auto grid=freeMap();
  for(unsigned y=46;y<100;++y)for(unsigned x=0;x<100;++x)grid.cells[y*100+x]=100;
  const std::vector<Point> physical{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  const auto original=grid.cells;
  ASSERT_TRUE(poseFree(grid,physical,2.,2.155,M_PI_2));
  ASSERT_FALSE(poseFree(grid,padded,2.,2.155,M_PI_2));
  const auto stand=departureStand(grid,physical,padded,2.,2.155,M_PI_2,0.);
  EXPECT_LT(stand.second,2.155);
  EXPECT_TRUE(escapePathFree(grid,physical,padded,2.,2.155,M_PI_2,stand.first-2.,stand.second-2.155));
  EXPECT_TRUE(turnFree(grid,padded,stand.first,stand.second,M_PI_2,0.));
  EXPECT_EQ(grid.cells,original);
  const auto inside=departureStand(grid,physical,padded,2.,2.22,M_PI_2,0.);
  EXPECT_EQ(inside,(Point{2.,2.22}));
}

TEST(RecoveryGeometry, TightFinalStandIncludesTheRemainingHeadingCorrection) {
  auto grid=freeMap();
  for(unsigned y=0;y<40;++y)for(unsigned x=0;x<100;++x)grid.cells[y*100+x]=100;
  const std::vector<Point> physical{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  const double x=1.925,y=2.153,yaw=-M_PI_2,from=yaw+.04;
  const auto final_only=goalStand(grid,padded,x,y,yaw,.05);
  ASSERT_TRUE(final_only);
  EXPECT_FALSE(turnFree(grid,padded,final_only->first,final_only->second,from,yaw));
  const auto stand=goalStand(grid,padded,x,y,yaw,.05,from);
  ASSERT_TRUE(stand);
  EXPECT_TRUE(turnFree(grid,padded,stand->first,stand->second,from,yaw));
  EXPECT_LE(std::hypot(stand->first-x,stand->second-y),.05);
  EXPECT_TRUE(escapePathFree(grid,physical,padded,2.,2.155,from,
      stand->first-2.,stand->second-2.155,yaw-from,nullptr,true));
}

TEST(RecoveryGeometry, CompleteClosingConnectionIsLongerThanOneEscapeCommand) {
  auto grid=freeMap();
  for(unsigned y=0;y<40;++y)for(unsigned x=0;x<100;++x)grid.cells[y*100+x]=100;
  const std::vector<Point> physical{{.1,.225},{.1,-.225},{-.1,-.225},{-.1,.225}};
  const std::vector<Point> padded{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  const double yaw=-M_PI_2,from=yaw+.04;
  const auto stand=goalStand(grid,padded,1.4,2.153,yaw,.05,from);
  ASSERT_TRUE(stand);
  const double dx=stand->first-2.,dy=stand->second-2.155;
  EXPECT_FALSE(escapePathFree(grid,physical,padded,2.,2.155,from,dx,dy,yaw-from,nullptr,true));
  EXPECT_TRUE(recedingPathFree(grid,physical,padded,2.,2.155,from,dx,dy,yaw-from,nullptr,true));
  grid.cells[grid.index(1.7,2.2)]=100;
  EXPECT_FALSE(recedingPathFree(grid,physical,padded,2.,2.155,from,dx,dy,yaw-from,nullptr,true));
}
