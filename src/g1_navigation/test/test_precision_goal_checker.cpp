#include <gtest/gtest.h>
#include <deque>
#include <rcl/time.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_core/controller.hpp>
#include <pluginlib/class_loader.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "../src/precision_control.hpp"
#include "../src/navigation_recovery_geometry.hpp"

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
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> tracking(bool hardware=false) {
    node->declare_parameter("controller_frequency",10.);
    node->declare_parameter("FollowPath.motion_model",std::string("Omni"));
    node->declare_parameter("FollowPath.model_dt",.1);
    node->declare_parameter("FollowPath.batch_size",1000);
    node->declare_parameter("FollowPath.time_steps",35);
    node->declare_parameter("FollowPath.vx_max",.5);
    node->declare_parameter("FollowPath.vx_min",-.25);
    node->declare_parameter("FollowPath.vy_max",.25);
    node->declare_parameter("FollowPath.wz_max",.5);
    node->declare_parameter("FollowPath.heading_response_time",hardware?.35:1.2);
    node->declare_parameter("FollowPath.heading_min_translation",hardware?.10:0.);
    node->declare_parameter("FollowPath.heading_min_lateral_translation",hardware?.13:0.);
    node->declare_parameter("FollowPath.vx_std",.12);
    node->declare_parameter("FollowPath.vy_std",.10);
    node->declare_parameter("FollowPath.wz_std",.16);
    node->declare_parameter("escape_body_footprint",std::string("[[0.1,0.225],[0.1,-0.225],[-0.1,-0.225],[-0.1,0.225]]"));
    // These are the critics active inside the real configuration's final
    // 15 cm. Path and forward-preference critics have already faded out.
    node->declare_parameter("FollowPath.critics",std::vector<std::string>{
        "ConstraintCritic","CostCritic","GoalCritic","GoalAngleCritic","TwirlingCritic","G1MotionCritic"});
    node->declare_parameter("FollowPath.TwirlingCritic.cost_weight",1.);
    node->declare_parameter("FollowPath.CostCritic.consider_footprint",true);
    node->declare_parameter("FollowPath.GoalCritic.cost_weight",5.);
    node->declare_parameter("FollowPath.GoalCritic.threshold_to_consider",1.4);
    node->declare_parameter("FollowPath.GoalAngleCritic.cost_weight",3.);
    node->declare_parameter("FollowPath.GoalAngleCritic.threshold_to_consider",.15);
    auto map=std::make_shared<nav2_costmap_2d::Costmap2DROS>("trim_regression_map");
    map->set_parameters({rclcpp::Parameter("global_frame","odom"),
        rclcpp::Parameter("plugins",std::vector<std::string>{"inflation_layer"}),
        rclcpp::Parameter("footprint",std::string("[[0.16,0.285],[0.16,-0.285],[-0.16,-0.285],[-0.16,0.285]]")),
        rclcpp::Parameter("origin_x",-2.),rclcpp::Parameter("origin_y",-2.)});
    map->declare_parameter("inflation_layer.plugin",std::string("nav2_costmap_2d::InflationLayer"));
    map->configure();map->getCostmap()->resizeMap(100,100,.05,-2.,-2.);
    controller=controllers.createSharedInstance("g1_navigation::G1HeadingController");
    controller->configure(node,"FollowPath",map->getTfBuffer(),map);controller->activate();
    return map;
  }
  void target(double x=0.,double y=0.,double yaw=0.) {
    nav_msgs::msg::Path path;path.header.frame_id="odom";
    geometry_msgs::msg::PoseStamped goal;goal.header=path.header;goal.pose=pose(x,y,yaw);
    path.poses={goal};controller->setPlan(path);
  }
  geometry_msgs::msg::Twist command(double seconds,double x,double y,double yaw,
                                    const geometry_msgs::msg::Twist& velocity) {
    at(seconds);geometry_msgs::msg::PoseStamped current;current.header.frame_id="odom";
    current.pose=pose(x,y,yaw);
    return controller->computeVelocityCommands(current,velocity,checker.get()).twist;
  }
  void finish(const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>& map) {
    controller->deactivate();controller->cleanup();map->cleanup();
  }
  pluginlib::ClassLoader<nav2_core::GoalChecker> loader{"nav2_core","nav2_core::GoalChecker"};
  // LifecycleNode keeps weak publisher control blocks. Keep plugin libraries
  // loaded until that parent is destroyed, including the nested MPPI loader.
  pluginlib::ClassLoader<nav2_core::Controller> controllers{"nav2_core","nav2_core::Controller"};
  nav2_core::Controller::Ptr controller;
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

TEST_F(PrecisionPlugin, StationaryOutsideToleranceMustNeverBecomeSuccessful) {
  auto* consumer=dynamic_cast<g1_navigation::GoalReferenceConsumer*>(checker.get());
  ASSERT_NE(consumer,nullptr);
  for(int i=0;i<100;++i) {
    at(20.+i*.1);reference();consumer->setGoalError(.056,0.);
    EXPECT_FALSE(checker->isGoalReached(pose(0.,0.),pose(.056,0.),stopped));
  }
}

TEST_F(PrecisionPlugin, LastElevenCentimetresCloseDespiteLowSpeedAttenuationAndDelay) {
  auto map=tracking();target();
  double x=.11;bool reached=false;geometry_msgs::msg::Twist measured;
  std::deque<geometry_msgs::msg::Twist> queued(2);
  for(int i=0;i<100&&!reached;++i) {
    const auto c=command(80.+i*.1,x,0.,0.,measured);
    reached=checker->isGoalReached(pose(x,0.),pose(0.,0.),measured);
    queued.push_back(c);const auto applied=queued.front();queued.pop_front();
    measured=applied;
    // The active MuJoCo policy uses continuous gait amplitude below 0.1,
    // rather than a binary 0.11 m/s movement floor. Retain attenuation and
    // transport delay here; native joint simulation checks the actual plant.
    const double response=std::min(1.,std::hypot(applied.linear.x,applied.linear.y)/.1);
    measured.linear.x*=response;measured.linear.y*=response;
    x+=measured.linear.x*.1;
    EXPECT_GT(x,-.05); // A delayed last step must not walk through the goal.
  }
  EXPECT_TRUE(reached);EXPECT_LT(std::abs(x),.05);
  finish(map);
}

TEST_F(PrecisionPlugin, DelayedLateralStepsSettleWithoutRepeatedGoalCrossings) {
  auto map=tracking();target();
  for(const double initial:{.14,.40}) {
    SCOPED_TRACE(initial);
    double y=initial;bool reached=false,walking=false;int crossings=0,starts=0;double previous=y;
    int landing_cycle=-1;
    geometry_msgs::msg::Twist measured;
    // The hardware trace's lateral response follows the requested speed by
    // roughly one second. A short goal must settle with that gait response.
    std::deque<geometry_msgs::msg::Twist> queued(8);
    for(int i=0;i<200&&!reached;++i) {
      const auto c=command(80.+i*.1,0.,y,0.,measured);
      const bool moving=std::abs(c.linear.y)>1e-6;
      if(moving&&!walking)++starts;
      walking=moving;
      reached=checker->isGoalReached(pose(0.,y),pose(0.,0.),measured);
      queued.push_back(c);const auto request=queued.front();queued.pop_front();
      measured.linear.y+=(request.linear.y-measured.linear.y)*.3;
      y+=measured.linear.y*.1;
      if(landing_cycle<0&&std::abs(y)<=.15)landing_cycle=i+1;
      if(y*previous<0.)++crossings;
      previous=y;
    }
    EXPECT_TRUE(reached);EXPECT_LE(crossings,1);EXPECT_EQ(starts,1);EXPECT_LT(std::abs(y),.05);
    if(initial==.40) {
      // Travel the outer 25 cm without applying the landing speed to it.
      RecordProperty("milliseconds_to_last_15cm",100*landing_cycle);
      EXPECT_GT(landing_cycle,0);EXPECT_LT(landing_cycle,37);
    }
  }
  finish(map);
}

TEST_F(PrecisionPlugin, FinalSevenCentimetresOvercomeWalkingDeadbandAndDelay) {
  auto map=tracking();target();
  double x=.035,y=.058;bool reached=false;
  geometry_msgs::msg::Twist measured;
  std::deque<geometry_msgs::msg::Twist> queued(8);
  for(int i=0;i<200&&!reached;++i) {
    auto c=command(80.+i*.1,x,y,0.,measured);
    reached=checker->isGoalReached(pose(x,y),pose(0.,0.),measured);
    // Recorded final commands around 5 cm/s produced no actual walking.
    if(std::hypot(c.linear.x,c.linear.y)<.065)c.linear.x=c.linear.y=0.;
    queued.push_back(c);const auto request=queued.front();queued.pop_front();
    measured.linear.x+=(request.linear.x-measured.linear.x)*.3;
    measured.linear.y+=(request.linear.y-measured.linear.y)*.3;
    x+=measured.linear.x*.1;y+=measured.linear.y*.1;
  }
  EXPECT_TRUE(reached);EXPECT_LT(std::hypot(x,y),.05);
  finish(map);
}

TEST_F(PrecisionPlugin, QuickWalkingResponseDoesNotKeepStoppingOutsideArrival) {
  auto map=tracking();target();
  double x=.30;bool reached=false;int starts=0;bool walking=false;
  geometry_msgs::msg::Twist measured;
  std::deque<geometry_msgs::msg::Twist> queued(2);
  int i=0;
  for(;i<120&&!reached;++i) {
    auto c=command(80.+i*.1,x,0.,0.,measured);
    const bool requested=std::abs(c.linear.x)>.065;
    if(requested&&!walking)++starts;
    walking=requested;
    if(!requested)c.linear.x=0.;
    reached=checker->isGoalReached(pose(x,0.),pose(0.,0.),measured);
    queued.push_back(c);const auto request=queued.front();queued.pop_front();
    measured.linear.x+=(request.linear.x-measured.linear.x)*.3;
    x+=measured.linear.x*.1;
  }
  RecordProperty("arrival_seconds",i*.1);RecordProperty("walking_starts",starts);
  EXPECT_TRUE(reached);EXPECT_LE(starts,2);
  finish(map);
}

TEST_F(PrecisionPlugin, HardwareApproachCrossesMeasuredDeadbandInEveryDirection) {
  auto map=tracking(true);
  for(const double direction:{0.,.6,M_PI_2,2.8}) {
    target();checker->reset();
    double x=.24*std::cos(direction),y=.24*std::sin(direction);bool reached=false;
    geometry_msgs::msg::Twist measured;
    std::deque<geometry_msgs::msg::Twist> queued(2);
    int i=0;
    for(;i<160&&!reached;++i) {
      auto c=command(200.+direction*100.+i*.1,x,y,0.,measured);
      reached=checker->isGoalReached(pose(x,y),pose(0.,0.),measured);
      // This live session stayed still at 0.066 m/s; 0.10--0.15 m/s moved.
      if(std::hypot(c.linear.x,c.linear.y)<.09)c.linear.x=c.linear.y=0.;
      queued.push_back(c);const auto request=queued.front();queued.pop_front();
      measured.linear.x+=(request.linear.x-measured.linear.x)*.5;
      measured.linear.y+=(request.linear.y-measured.linear.y)*.5;
      x+=measured.linear.x*.1;y+=measured.linear.y*.1;
    }
    EXPECT_TRUE(reached)<<direction;EXPECT_LT(i*.1,8.);EXPECT_LT(std::hypot(x,y),.05);
  }
  finish(map);
}

TEST_F(PrecisionPlugin, GaitVelocityRippleKeepsTheFinalApproachContinuous) {
  auto map=tracking();target();
  double centre=.30,sway=0.,amplitude=0.,mean_velocity=0.;
  bool reached=false,walking=false;int starts=0,steps=0;
  geometry_msgs::msg::Twist measured,smoothed;
  for(;steps<120&&!reached;++steps) {
    const double x=centre+sway;
    const auto c=command(80.+steps*.1,x,0.,0.,measured);
    reached=checker->isGoalReached(pose(x,0.),pose(0.,0.),measured);
    const bool next=std::abs(c.linear.x)>.03;
    if(next&&!walking)++starts;
    walking=next;
    smoothed.linear.x+=std::clamp(c.linear.x-smoothed.linear.x,-.05,.05);
    mean_velocity+=(smoothed.linear.x-mean_velocity)*(1.-std::exp(-.1/.25));
    centre+=mean_velocity*.1;
    amplitude+=(.012*std::min(1.,std::abs(smoothed.linear.x)/.1)-amplitude)*.35;
    const double next_sway=amplitude*std::sin(2*M_PI*(steps+1)*.1/.5);
    measured.linear.x=mean_velocity+(next_sway-sway)/.1;
    sway=next_sway;
  }
  RecordProperty("arrival_seconds",steps*.1);RecordProperty("walking_starts",starts);
  EXPECT_TRUE(reached);EXPECT_LE(starts,2);EXPECT_LT(steps*.1,6.);
  EXPECT_LT(std::abs(centre+sway),.05);
  finish(map);
}

TEST_F(PrecisionPlugin, SettlingBodySwayDoesNotTriggerAnotherWalkingStep) {
  auto map=tracking();target();
  command(40.,.035,0.,0.,stopped);
  for(int i=1;i<=8;++i) {
    const double x=i%2?.056:.035;
    const auto c=command(40.+i*.1,x,0.,0.,stopped);
    EXPECT_DOUBLE_EQ(c.linear.x,0.);EXPECT_DOUBLE_EQ(c.linear.y,0.);
    EXPECT_FALSE(checker->isGoalReached(pose(x,0.),pose(0.,0.),stopped));
  }
  bool reached=false;
  for(int i=9;i<=19;++i) {
    command(40.+i*.1,.035,0.,0.,stopped);
    reached|=checker->isGoalReached(pose(.035,0.),pose(0.,0.),stopped);
  }
  EXPECT_TRUE(reached);finish(map);
}

TEST_F(PrecisionPlugin, DelayedFinalTurnStopsOnHeadingWithoutRepeatedReversals) {
  auto map=tracking();target();
  double x=.14,y=0.,heading=-M_PI_2,overshoot=0.;bool reached=false;
  int direction=0,reversals=0,steps=0;
  geometry_msgs::msg::Twist measured,smoothed;
  // Fit to the 2026-11-29 simulation output/odometry: angular response
  // time constant about 0.45 s. The normal velocity smoother also ramps
  // zero requests, so returning zero does not stop the physical turn.
  for(;steps<200&&!reached;++steps) {
    const auto c=command(80.+steps*.1,x,y,heading,measured);
    reached=checker->isGoalReached(pose(x,y,heading),pose(0.,0.),measured);
    if(std::abs(c.angular.z)>.04) {
      const int next=c.angular.z>0?1:-1;
      if(direction&&direction!=next)++reversals;
      direction=next;
    }
    smoothed.linear.x+=std::clamp(c.linear.x-smoothed.linear.x,-.05,.05);
    smoothed.linear.y+=std::clamp(c.linear.y-smoothed.linear.y,-.04,.04);
    smoothed.angular.z+=std::clamp(c.angular.z-smoothed.angular.z,-.05,.05);
    measured.linear.x+=(smoothed.linear.x-measured.linear.x)*(1-std::exp(-.1/.3));
    measured.linear.y+=(smoothed.linear.y-measured.linear.y)*(1-std::exp(-.1/.3));
    measured.angular.z+=(smoothed.angular.z-measured.angular.z)*(1-std::exp(-.1/.45));
    x+=(std::cos(heading)*measured.linear.x-std::sin(heading)*measured.linear.y)*.1;
    y+=(std::sin(heading)*measured.linear.x+std::cos(heading)*measured.linear.y)*.1;
    heading+=measured.angular.z*.1;overshoot=std::max(overshoot,heading);
  }
  RecordProperty("arrival_seconds",steps*.1);RecordProperty("turn_reversals",reversals);
  RecordProperty("overshoot_degrees",overshoot*180/M_PI);
  EXPECT_TRUE(reached);EXPECT_LE(reversals,1);EXPECT_LT(overshoot,.10);
  finish(map);
}

TEST_F(PrecisionPlugin, ModerateFinalTurnStartsBeforeTheLastTwentyCentimetres) {
  auto map=tracking();target(0.,0.,1.4);
  const auto c=command(80.,.5,0.,0.,stopped);
  EXPECT_GE(c.angular.z,.049); // One 0.1 s acceleration step toward the goal heading.
  EXPECT_GT(std::hypot(c.linear.x,c.linear.y),0.);
  finish(map);
}

TEST_F(PrecisionPlugin, NearBenchClosingChoosesAStandThatFitsItsRemainingTurn) {
  auto map=tracking();auto* costs=map->getCostmap();
  for(unsigned y=0;y<costs->getSizeInCellsY();++y)
    for(unsigned x=0;x<costs->getSizeInCellsX();++x) {
      double wx,wy;costs->mapToWorld(x,y,wx,wy);
      if(wy<0.)costs->setCost(x,y,254);
    }
  target(-.075,.153,-M_PI_2);
  // The nearest final-angle stand is only 3 mm clear, too close for the
  // measured 2.3 degree yaw difference. Another stand fits in the same 5 cm circle.
  geometry_msgs::msg::Twist correction;
  EXPECT_NO_THROW(correction=command(80.,0.,.155,-M_PI_2+.04,stopped));
  EXPECT_GT(std::hypot(correction.linear.x,correction.linear.y),.01);
  const double heading=-M_PI_2+.04;
  EXPECT_LT(std::cos(heading)*correction.linear.x-std::sin(heading)*correction.linear.y,0.);
  EXPECT_GT(std::sin(heading)*correction.linear.x+std::cos(heading)*correction.linear.y,0.);
  finish(map);
}

TEST_F(PrecisionPlugin, PrealignedApproachContinuesBeyondTheShortEscapeDistance) {
  auto map=tracking();auto* costs=map->getCostmap();
  for(unsigned y=0;y<costs->getSizeInCellsY();++y)
    for(unsigned x=0;x<costs->getSizeInCellsX();++x) {
      double wx,wy;costs->mapToWorld(x,y,wx,wy);
      if(wy<0.)costs->setCost(x,y,254);
    }
  target(0.,.153,-M_PI_2);
  EXPECT_LT(command(80.,.4,.35,0.,stopped).angular.z,0.);
  geometry_msgs::msg::Twist correction;
  // Allow the commanded turn to ramp down before checking translation speed.
  for(int i=1;i<=5;++i)
    EXPECT_NO_THROW(correction=command(80.+.1*i,.58,.155,-M_PI_2+.04,stopped));
  const double heading=-M_PI_2+.04;
  EXPECT_LT(std::cos(heading)*correction.linear.x-std::sin(heading)*correction.linear.y,-.01);
  EXPECT_GT(std::sin(heading)*correction.linear.x+std::cos(heading)*correction.linear.y,0.);
  finish(map);
}

TEST_F(PrecisionPlugin, NativeTrackingCrossesANarrowDoorWithDelayAndLowSpeedAttenuation) {
  auto map=tracking();target(1.2);auto* costs=map->getCostmap();
  for(unsigned my=0;my<costs->getSizeInCellsY();++my)
    for(unsigned mx=0;mx<costs->getSizeInCellsX();++mx) {
      double wx,wy;costs->mapToWorld(mx,my,wx,wy);
      if(wx>=.4&&wx<=.7&&std::abs(wy)>=.4)costs->setCost(mx,my,254);
    }
  g1_navigation::recovery::Grid grid;grid.width=costs->getSizeInCellsX();grid.height=costs->getSizeInCellsY();
  grid.resolution=costs->getResolution();grid.x=costs->getOriginX();grid.y=costs->getOriginY();
  grid.occupied=254;grid.unknown=255;grid.cells.assign(costs->getCharMap(),costs->getCharMap()+grid.width*grid.height);
  const std::vector<g1_navigation::recovery::Point> body{{.16,.285},{.16,-.285},{-.16,-.285},{-.16,.285}};
  geometry_msgs::msg::Twist measured,smoothed;std::deque<geometry_msgs::msg::Twist> queued(2);
  double x=0.,y=0.,yaw=0.;bool reached=false;
  for(int i=0;i<180&&!reached;++i) {
    const auto c=command(120.+i*.1,x,y,yaw,measured);
    reached=checker->isGoalReached(pose(x,y,yaw),pose(1.2,0.),measured);
    smoothed.linear.x+=std::clamp(c.linear.x-smoothed.linear.x,-.05,.05);
    smoothed.linear.y+=std::clamp(c.linear.y-smoothed.linear.y,-.04,.04);
    smoothed.angular.z+=std::clamp(c.angular.z-smoothed.angular.z,-.05,.05);
    queued.push_back(smoothed);const auto applied=queued.front();queued.pop_front();
    measured=applied;
    const double response=std::min(1.,std::hypot(measured.linear.x,measured.linear.y)/.1);
    measured.linear.x*=response;measured.linear.y*=response;
    x+=(std::cos(yaw)*measured.linear.x-std::sin(yaw)*measured.linear.y)*.1;
    y+=(std::sin(yaw)*measured.linear.x+std::cos(yaw)*measured.linear.y)*.1;
    yaw+=measured.angular.z*.1;
    EXPECT_TRUE(g1_navigation::recovery::poseFree(grid,body,x,y,yaw));
  }
  EXPECT_TRUE(reached);EXPECT_LT(std::hypot(x-1.2,y),.05);finish(map);
}

TEST_F(PrecisionPlugin, StationaryLowSpeedReseedKeepsPlanAndExternalLimit) {
  auto map=tracking();target(.9,0.,0.);controller->setSpeedLimit(6.,true);
  geometry_msgs::msg::Twist stopped;
  for(int k=0;k<45;++k) {
    // Frequent route refreshes with an unchanged goal must not erase the
    // stationary-response window. Exercise the real native reset() path.
    if(k%10==0)target(.9,0.,0.);
    const auto v=command(100.+k*.1,0.,0.,0.,stopped);
    EXPECT_TRUE(std::isfinite(v.linear.x+v.linear.y+v.angular.z));
    // Native temporal filtering can overshoot a 0.03 m/s cap by a few mm/s;
    // a reset must not restore the unscaled 0.5 m/s constraint instead.
    EXPECT_LE(std::abs(v.linear.x),.04);
    EXPECT_LE(std::abs(v.linear.y),.025);
    EXPECT_LE(std::abs(v.angular.z),.04);
  }
  finish(map);
}

TEST_F(PrecisionPlugin, StalledDiagonalApproachStartsCheckedClosingBeforeProgressTimeout) {
  auto map=tracking();
  constexpr double gx=.527,gy=.233,goal_yaw=.162;
  target(gx,gy,goal_yaw);
  double x=0.,y=0.,yaw=-.383;
  geometry_msgs::msg::Twist measured;
  std::deque<geometry_msgs::msg::Twist> queued(2);
  bool correcting=false,reached=false;
  for(int i=0;i<130&&!reached;++i) {
    if(i%10==0)target(gx,gy,goal_yaw);
    const auto c=command(120.+i*.1,x,y,yaw,measured);
    if(!correcting) {
      // Replay the stationary interval at the recorded goal distance and
      // heading. Wait for the bounded command that couples yaw and XY.
      correcting=std::hypot(c.linear.x,c.linear.y)>=.135&&c.angular.z>=.25;
      if(!correcting)continue;
      EXPECT_GE(i,20);
      EXPECT_LT(i,60);
    }
    reached=checker->isGoalReached(pose(x,y,yaw),pose(gx,gy,goal_yaw),measured);
    queued.push_back(c);measured=queued.front();queued.pop_front();
    const double response=std::min(1.,std::hypot(measured.linear.x,measured.linear.y)/.1);
    measured.linear.x*=response;measured.linear.y*=response;
    x+=(std::cos(yaw)*measured.linear.x-std::sin(yaw)*measured.linear.y)*.1;
    y+=(std::sin(yaw)*measured.linear.x+std::cos(yaw)*measured.linear.y)*.1;
    yaw+=measured.angular.z*.1;
  }
  EXPECT_TRUE(correcting);
  EXPECT_TRUE(reached);
  finish(map);
}

TEST_F(PrecisionPlugin, ConfiguredFiveCentimetreGoalDoesNotHideASmallerArrivalCircle) {
  auto map=tracking();target();bool reached=false;
  for(int i=0;i<=10;++i) {
    const auto c=command(80.+i*.1,.045,0.,0.,stopped);
    EXPECT_DOUBLE_EQ(c.linear.x,0.);EXPECT_DOUBLE_EQ(c.linear.y,0.);
    reached|=checker->isGoalReached(pose(.045,0.),pose(0.,0.),stopped);
  }
  EXPECT_TRUE(reached);finish(map);
}

TEST_F(PrecisionPlugin, RecordedSideStepStallCompletesWithTheOriginalArrivalTolerance) {
  auto map=tracking(true);
  constexpr double gx=-.500076,gy=-.002371,goal_yaw=1.611643;
  target(gx,gy,goal_yaw);
  for(const double deadband:{.12,.138}) {
    SCOPED_TRACE(deadband);
    double x=-.443,y=-.001,yaw=1.592;
    geometry_msgs::msg::Twist measured;
    std::deque<geometry_msgs::msg::Twist> queued(2);
    bool reached=false;int step_at=-1,cycles=0;
    for(;cycles<60&&!reached;++cycles) {
      if(cycles%10==0)target(gx,gy,goal_yaw);
      const auto c=command(100.+1000.*deadband+cycles*.1,x,y,yaw,measured);
      reached=checker->isGoalReached(pose(x,y,yaw),pose(gx,gy,goal_yaw),measured);
      if(c.linear.y>=deadband&&step_at<0)step_at=cycles;
      queued.push_back(c);const auto applied=queued.front();queued.pop_front();
      // Approximate the first step with a delay and a lateral deadband.
      const double response=std::abs(applied.linear.y)>=deadband?1.:0.;
      const double blend=1.-std::exp(-.1/.25);
      measured.linear.x+=blend*(response*applied.linear.x-measured.linear.x);
      measured.linear.y+=blend*(response*applied.linear.y-measured.linear.y);
      x+=(std::cos(yaw)*measured.linear.x-std::sin(yaw)*measured.linear.y)*.1;
      y+=(std::sin(yaw)*measured.linear.x+std::cos(yaw)*measured.linear.y)*.1;
    }
    if(deadband==.12) {
      // The directional walking speed clears this deadband on the first ramp.
      EXPECT_GE(step_at,2);EXPECT_LT(step_at,5);
      RecordProperty("standard_step_ms",step_at*100);
    }else {
      // A larger deadband exercises the measured no-progress boost.
      EXPECT_GE(step_at,8);EXPECT_LT(step_at,15);
      RecordProperty("boosted_step_ms",step_at*100);
    }
    EXPECT_TRUE(reached);EXPECT_LT(cycles,40);
    EXPECT_LE(std::hypot(x-gx,y-gy),.05);
  }
  finish(map);
}

TEST_F(PrecisionPlugin, MovingApproachLeavesRoomForTheBodyToSettle) {
  auto map=tracking();target();
  geometry_msgs::msg::Twist moving;moving.linear.x=.07;
  const auto approach=command(80.,-.043,0.,0.,moving);
  EXPECT_GT(approach.linear.x,0.);
  EXPECT_FALSE(checker->isGoalReached(pose(-.043,0.),pose(0.,0.),moving));
  const auto stop=command(80.1,-.032,0.,0.,moving);
  EXPECT_DOUBLE_EQ(stop.linear.x,0.);
  bool reached=false;
  for(int i=2;i<=12;++i) {
    const auto c=command(80.+i*.1,-.043,0.,0.,stopped);
    EXPECT_DOUBLE_EQ(c.linear.x,0.);
    reached|=checker->isGoalReached(pose(-.043,0.),pose(0.,0.),stopped);
  }
  EXPECT_TRUE(reached);finish(map);
}

TEST_F(PrecisionPlugin, MovingInsideTheArrivalCircleCanFinishItsStepEarly) {
  auto map=tracking();target();
  geometry_msgs::msg::Twist walking;walking.linear.x=.04;
  EXPECT_GT(command(80.,-.066,0.,0.,walking).linear.x,0.);
  // One position sample inside the circle can be the stance shifting.
  EXPECT_GT(command(80.1,-.045,0.,0.,walking).linear.x,0.);
  EXPECT_GT(command(80.2,-.045,0.,0.,walking).linear.x,0.);
  // The sustained position and remaining travel now fit the arrival circle.
  EXPECT_DOUBLE_EQ(command(80.3,-.045,0.,0.,walking).linear.x,0.);
  EXPECT_DOUBLE_EQ(command(80.4,-.047,0.,0.,walking).linear.x,0.);
  finish(map);
}

TEST_F(PrecisionPlugin, LastPositionCorrectionRetainsYawFeedback) {
  auto map=tracking();target(0.,0.,.15);
  const auto c=command(80.,-.11,0.,0.,stopped);
  EXPECT_GT(c.linear.x,0.);EXPECT_GT(c.angular.z,0.);
  EXPECT_LE(std::hypot(c.linear.x,c.linear.y),.12);
  finish(map);
}

TEST_F(PrecisionPlugin, LandingIgnoresSmallHeadingSwayAndCorrectsLargerDrift) {
  auto map=tracking();target();
  for(int i=0;i<6;++i) {
    const auto c=command(80.+i*.1,-.12+.003*i,0.,i%2?.035:-.035,stopped);
    EXPECT_GT(c.linear.x,0.);
    EXPECT_DOUBLE_EQ(c.angular.z,0.);
  }
  const auto correction=command(80.6,-.10,0.,.12,stopped);
  EXPECT_LT(correction.angular.z,0.);
  finish(map);
}

TEST_F(PrecisionPlugin, ExactOrOneCentimetrePositionStillCompletesTheFinalHeading) {
  auto map=tracking();target(0.,0.,1.2);
  for(int i=0;i<6;++i) {
    const auto c=command(80.+i*.1,i%2?.01:0.,0.,0.,stopped);
    // Position is already good. Keep turning without inventing an XY step
    // or handing the unfinished heading back to path tracking every cycle.
    EXPECT_NEAR(c.linear.x,0.,1e-8);EXPECT_NEAR(c.linear.y,0.,1e-8);
    EXPECT_GT(c.angular.z,0.);
    EXPECT_FALSE(checker->isGoalReached(pose(0.,0.),pose(0.,0.,1.2),stopped));
  }
  finish(map);
}

TEST_F(PrecisionPlugin, ClosingCanLeaveAnExistingPaddingOverlapTowardItsFreeStand) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.65,0.,0.);
  geometry_msgs::msg::Twist c;
  ASSERT_NO_THROW(c=command(80.,.755,0.,0.,stopped));
  EXPECT_LT(c.linear.x,0.);
  EXPECT_LE(std::abs(c.angular.z),.12);
  finish(map);
}

TEST_F(PrecisionPlugin, ExternalSpeedLimitBoundsCorrectionEvenWithQueuedFasterMotion) {
  auto map=tracking();target();controller->setSpeedLimit(20.,true);
  geometry_msgs::msg::Twist measured;measured.linear.x=.3;measured.linear.y=.1;measured.angular.z=.05;
  const auto c=command(80.,-.11,0.,0.,measured);
  EXPECT_LE(std::abs(c.linear.x),.1+1e-9);EXPECT_LE(std::abs(c.linear.y),.05+1e-9);
  EXPECT_LE(std::abs(c.angular.z),.1+1e-9);finish(map);
}

TEST_F(PrecisionPlugin, TightGoalTurnsInRoomAndCompensatesTranslationalDrift) {
  auto map=tracking();
  auto* grid=map->getCostmap();
  // Goal x=.65 needs a small stand offset at yaw=pi/2. Its full turn does
  // not fit beside the wall, while the current pose has room to turn safely.
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.65,0.,M_PI/2);
  const auto early=command(78.,.32,0.,0.,stopped);
  EXPECT_NEAR(early.linear.x,0.,1e-6);
  EXPECT_NEAR(early.angular.z,.05,1e-6);
  const auto begin=command(80.,.5,0.,0.,stopped);
  EXPECT_GT(begin.angular.z,0.);
  geometry_msgs::msg::Twist drift;drift.linear.x=.035;drift.angular.z=.05;
  const auto compensate=command(80.1,.52,.01,.01,drift);
  EXPECT_LT(compensate.linear.x,0.);EXPECT_GT(compensate.angular.z,0.);
  finish(map);
}

TEST_F(PrecisionPlugin, AlignedWorkstationApproachKeepsHeadingUntilArrival) {
  auto map=tracking();auto* grid=map->getCostmap();
  // A narrow entrance really requires final-heading alignment while the
  // goal is still a metre away. Do not turn back into its sides on replans.
  for(unsigned x=50;x<80;++x){grid->setCost(x,34,254);grid->setCost(x,45,254);}
  target(1.2,0.,M_PI_2);
  const auto begin=command(80.,.20,0.,0.,stopped);
  EXPECT_GT(begin.angular.z,0.);EXPECT_NEAR(begin.linear.x,0.,1e-6);
  command(80.1,.20,0.,M_PI_2,stopped);
  geometry_msgs::msg::Twist c;
  for(int i=0;i<8;++i) {
    target(1.2,0.,M_PI_2);
    c=command(80.2+i*.1,.25,0.,M_PI_2-.15,stopped);
  }
  EXPECT_GT(c.angular.z,.20);EXPECT_LT(c.linear.y,-.10);
  finish(map);
}

TEST_F(PrecisionPlugin, LargeTurnAlignsEarlierWhenTheFinalStandCannotTurn) {
  auto map=tracking();auto* grid=map->getCostmap();
  // The final orientation just fits beside the wall, but the intermediate
  // orientations do not. The earlier braking pose has room for the turn.
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(59,y,254);
  target(.64,0.,2.5);
  const auto c=command(80.,-.16,0.,0.,stopped);
  EXPECT_NEAR(c.linear.x,0.,1e-6);
  EXPECT_NEAR(c.angular.z,.05,1e-6);
  finish(map);
}

TEST_F(PrecisionPlugin, EntryDecisionIncludesTheMeasuredStoppingDistance) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned x=50;x<80;++x){grid->setCost(x,35,254);grid->setCost(x,44,254);}
  target(1.2,0.,M_PI_2);
  // At x=.1 a stationary robot can still advance; at 0.2 m/s its
  // stopping anchor is x=.16, the last safe turning region.
  geometry_msgs::msg::Twist moving;moving.linear.x=.2;
  const auto c=command(80.,.1,0.,0.,moving);
  EXPECT_NEAR(c.angular.z,.05,1e-6);
  finish(map);
}

TEST_F(PrecisionPlugin, DistantTightStandDoesNotStartALongSidewaysApproach) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(69,y,254);
  target(1.2,0.,M_PI_2);
  geometry_msgs::msg::Twist c;
  for(int i=0;i<4;++i)c=command(80.+.1*i,0.,0.,0.,stopped);
  EXPECT_GT(c.linear.x,.05);
  EXPECT_LT(std::abs(c.angular.z),.15);
  finish(map);
}

TEST_F(PrecisionPlugin, FreeGoalContinuesTrackingInsteadOfHoldingAnEarlyTurningAnchor) {
  auto map=tracking();target(.85,0.,M_PI_2);
  geometry_msgs::msg::Twist moving;moving.linear.x=.2;
  geometry_msgs::msg::Twist c;
  for(int i=0;i<4;++i)c=command(80.+i*.1,.02*i,0.,0.,moving);
  EXPECT_GT(c.linear.x,.01); // Continue the open approach while steering.
  EXPECT_LT(std::abs(c.angular.z),.15); // Do not pursue the final yaw out here.
  finish(map);
}

TEST_F(PrecisionPlugin, ClearApproachStartsPositionAndHeadingFeedbackEarlier) {
  auto map=tracking();
  target(.38,0.,.02);
  auto c=command(80.,0.,0.,0.,stopped);
  EXPECT_NEAR(c.linear.x,.05,1e-6);
  EXPECT_NEAR(c.angular.z,.05,1e-6);
  target(.19,0.,.7);
  c=command(82.,0.,0.,0.,stopped);
  EXPECT_NEAR(c.linear.x,.05,1e-6);
  EXPECT_NEAR(c.angular.z,.05,1e-6);
  finish(map);
}

TEST_F(PrecisionPlugin, OpenReversalTurnsWhileMakingPositionProgress) {
  auto map=tracking();target(.98,0.,-2.9);
  double x=0.,y=0.,yaw=0.;bool reached=false;
  geometry_msgs::msg::Twist measured;measured.linear.x=.18;
  std::deque<geometry_msgs::msg::Twist> queued(2,measured);
  for(int i=0;i<150&&!reached;++i) {
    const auto c=command(80.+i*.1,x,y,yaw,measured);
    reached=checker->isGoalReached(pose(x,y,yaw),pose(.98,0.,-2.9),measured);
    queued.push_back(c);measured=queued.front();queued.pop_front();
    measured.linear.x*=.8;measured.linear.y*=.8;measured.angular.z*=.8;
    x+=.1*(std::cos(yaw)*measured.linear.x-std::sin(yaw)*measured.linear.y);
    y+=.1*(std::sin(yaw)*measured.linear.x+std::cos(yaw)*measured.linear.y);
    yaw+=.1*measured.angular.z;
    if(i==30){EXPECT_GT(x,.26);EXPECT_LT(yaw,-.8);}
    if(i==52){EXPECT_GT(x,.49);EXPECT_LT(yaw,-1.6);}
  }
  EXPECT_TRUE(reached);
  finish(map);
}

TEST_F(PrecisionPlugin, StartupChoosesCheckedForwardDepartureOnInvalidNativeRollouts) {
  auto map=tracking();auto* grid=map->getCostmap();
  // The rear margin touches a lethal cell, outside the physical footprint.
  for(unsigned y=32;y<49;++y)grid->setCost(36,y,254);
  // Trigger the native critic's full footprint test at the initial centre.
  grid->setCost(40,40,253);
  nav_msgs::msg::Path path;path.header.frame_id="odom";
  for(int i=0;i<=12;++i) {
    geometry_msgs::msg::PoseStamped point;point.header=path.header;point.pose=pose(.1*i,0.);
    path.poses.push_back(point);
  }
  controller->setPlan(path);
  const auto first=command(80.,0.,0.,0.,stopped);
  EXPECT_GT(first.linear.x,0.);
  EXPECT_NEAR(first.linear.y,0.,1e-8);
  EXPECT_NEAR(first.angular.z,0.,1e-8);
  grid->setCost(40,40,254);
  EXPECT_ANY_THROW(command(80.1,0.,0.,0.,stopped));
  finish(map);
}

TEST_F(PrecisionPlugin, ConstrainedStandUsesFullToleranceAndCompletesItsStop) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.65,0.,M_PI_2);
  geometry_msgs::msg::Twist moving;moving.linear.y=.07;moving.angular.z=.05;
  const auto c=command(40.,.605,0.,M_PI_2+.09,moving);
  EXPECT_DOUBLE_EQ(c.linear.x,0.);EXPECT_DOUBLE_EQ(c.linear.y,0.);EXPECT_DOUBLE_EQ(c.angular.z,0.);
  // Stopping is not success while the measured robot is still moving.
  EXPECT_FALSE(checker->isGoalReached(pose(.605,0.,M_PI_2+.09),pose(.65,0.,M_PI_2),moving));
  bool reached=false;
  for(int i=1;i<=10;++i) {
    command(40.+i*.1,.605,0.,M_PI_2+.09,stopped);
    reached|=checker->isGoalReached(pose(.605,0.,M_PI_2+.09),pose(.65,0.,M_PI_2),stopped);
  }
  EXPECT_TRUE(reached); // A 4.5 cm legal offset must not be forced into 3 cm.
  finish(map);
}

TEST_F(PrecisionPlugin, ExistingYawToleranceCanReclaimTheRequestedCentreBesideAWall) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.72,0.,.10);
  // Exact requested yaw clips the wall. A 0.05 rad adjustment fits the
  // centre and stays inside the original 0.1 rad heading tolerance.
  const auto c=command(80.,.71,-.09,0.,stopped);
  EXPECT_GT(c.linear.x,0.);
  EXPECT_GT(c.linear.y,0.);
  finish(map);
}

TEST_F(PrecisionPlugin, ConstrainedPrealignmentLeavesYawRoomAfterChoosingAStand) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.72,0.,.10);
  command(80.,.55,0.,.7,stopped);
  // The selected heading uses 0.05 rad of the 0.1 rad arrival tolerance.
  // Another 0.05 rad turn error would consume the entire remaining margin.
  const auto c=command(80.1,.55,0.,.09,stopped);
  EXPECT_NEAR(c.linear.x,0.,1e-6);EXPECT_NEAR(c.linear.y,0.,1e-6);
  EXPECT_LT(c.angular.z,-.05);
  finish(map);
}

TEST_F(PrecisionPlugin, PersistentStoppedExcursionResumesPositionFeedback) {
  auto map=tracking();target();
  command(40.,.035,0.,0.,stopped);
  for(int i=1;i<8;++i) {
    target(); // Ordinary replans must not interrupt completion of the last step.
    const auto c=command(40.+i*.1,.055,0.,0.,stopped);
    if(i>=3) { EXPECT_LT(c.linear.x,0.); }
    EXPECT_DOUBLE_EQ(c.linear.y,0.);
    EXPECT_FALSE(checker->isGoalReached(pose(.055,0.,0.),pose(0.,0.),stopped));
  }
  // The checker alone owns settling; an outside pose never counts as arrived.
  const auto c=command(40.9,.065,0.,.02,stopped);EXPECT_LT(c.linear.x,0.);
  target(.3);const auto fresh=command(41.,.035,0.,.02,stopped);
  EXPECT_GT(std::hypot(fresh.linear.x,fresh.linear.y)+std::abs(fresh.angular.z),0.);
  finish(map);
}

TEST_F(PrecisionPlugin, BrakingExcursionDoesNotRestartWalkingBeforeMotionEnds) {
  auto map=tracking();target();
  auto c=command(60.,.025,0.,0.,stopped);
  EXPECT_DOUBLE_EQ(c.linear.x,0.);
  geometry_msgs::msg::Twist coasting;coasting.linear.x=.06;
  for(int i=1;i<=5;++i) {
    target(); // Normal periodic replans retain the same braking decision.
    c=command(60.+i*.1,.056,0.,0.,coasting);
    EXPECT_DOUBLE_EQ(c.linear.x,0.);EXPECT_DOUBLE_EQ(c.linear.y,0.);
    EXPECT_FALSE(checker->isGoalReached(pose(.056,0.),pose(0.,0.),coasting));
  }
  bool reached=false;
  for(int i=6;i<=16;++i) {
    c=command(60.+i*.1,.022,0.,0.,stopped);
    EXPECT_DOUBLE_EQ(c.linear.x,0.);EXPECT_DOUBLE_EQ(c.linear.y,0.);
    reached|=checker->isGoalReached(pose(.022,0.),pose(0.,0.),stopped);
  }
  EXPECT_TRUE(reached);
  c=command(61.7,.056,0.,0.,stopped);
  EXPECT_FALSE(checker->isGoalReached(pose(.056,0.),pose(0.,0.),stopped));
  for(int i=18;i<=21;++i)c=command(60.+i*.1,.056,0.,0.,stopped);
  EXPECT_LT(c.linear.x,0.); // A persistent stopped offset resumes feedback.
  finish(map);
}

TEST_F(PrecisionPlugin, FastFinalApproachBrakesBeforeCrossingTolerance) {
  auto map=tracking();target();
  geometry_msgs::msg::Twist approaching;approaching.linear.x=.20;
  const auto c=command(80.,-.08,0.,0.,approaching);
  EXPECT_LT(c.linear.x,approaching.linear.x);
  EXPECT_GE(c.linear.x,0.); // Decelerate without asking for a reverse step.
  finish(map);
}

TEST_F(PrecisionPlugin, BlockedCentreClosesTowardItsFreeStandAndKeepsOriginalArrivalError) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.65,0.,M_PI_2);
  const auto c=command(80.,.59,.05,M_PI_2,stopped);
  // Slide along the wall toward the admissible stand rather than taking the
  // direct diagonal into the blocked requested centre.
  EXPECT_LT(c.linear.x,0.);
  EXPECT_LT(std::abs(c.linear.y),std::abs(c.linear.x));
  EXPECT_FALSE(checker->isGoalReached(pose(.59,.05,M_PI_2),pose(.65,0.,M_PI_2),stopped));
  // Being near the shifted stand cannot create another 5 cm arrival circle.
  command(80.1,.56,0.,M_PI_2,stopped);
  EXPECT_FALSE(checker->isGoalReached(pose(.56,0.,M_PI_2),pose(.65,0.,M_PI_2),stopped));
  finish(map);
}

TEST_F(PrecisionPlugin, ShiftedStandBrakesBeforeCrossingItsOwnTarget) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.65,0.,M_PI_2);
  geometry_msgs::msg::Twist c;
  for(int i=0;i<8;++i)c=command(90.+i*.1,.595,.005,M_PI_2,stopped);
  // Still outside the original arrival circle, but only millimetres from
  // its free stand. Repeated replans must not ramp this into a full step.
  EXPECT_GT(std::hypot(c.linear.x,c.linear.y),0.);
  EXPECT_LT(std::hypot(c.linear.x,c.linear.y),.08);
  EXPECT_FALSE(checker->isGoalReached(pose(.595,.005,M_PI_2),pose(.65,0.,M_PI_2),stopped));
  finish(map);
}

TEST_F(PrecisionPlugin, ClearedTemporaryObstacleReclaimsArrivalRoomFromCachedStand) {
  auto map=tracking();auto* grid=map->getCostmap();
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,254);
  target(.65,0.,M_PI_2);
  geometry_msgs::msg::Twist constrained;
  for(int i=0;i<8;++i)constrained=command(90.+i*.1,.595,.005,M_PI_2,stopped);
  EXPECT_LT(std::hypot(constrained.linear.x,constrained.linear.y),.065);
  for(unsigned y=0;y<grid->getSizeInCellsY();++y)grid->setCost(58,y,0);
  geometry_msgs::msg::Twist c;
  for(int i=0;i<8;++i)c=command(91.+i*.1,.595,.005,M_PI_2,stopped);
  EXPECT_GT(std::hypot(c.linear.x,c.linear.y),.065);
  // The direction now points to the original centre, not the cached stand.
  EXPECT_NEAR(c.linear.x*.055-c.linear.y*.005,0.,1e-6);
  EXPECT_LT(c.linear.y,0.); // Toward the now-free original centre.
  finish(map);
}

TEST_F(PrecisionPlugin, FinalTurnKeepsPositionFeedbackActive) {
  auto map=tracking();target(0.,0.,1.);
  geometry_msgs::msg::Twist measured;measured.linear.x=.04;measured.angular.z=.18;
  for(int i=0;i<8;++i) {
    const auto c=command(40.+i*.1,i%2?.065:.035,0.,i*.03,measured);
    EXPECT_GT(c.angular.z,0.);
    EXPECT_GT(std::hypot(c.linear.x,c.linear.y),1e-4);
  }
  finish(map);
}

TEST_F(PrecisionPlugin, ShortTranslationDoesNotForceARotatingRobotIntoABrakePhase) {
  auto map=tracking();target(.11,0.,1.);
  geometry_msgs::msg::Twist rotating;rotating.angular.z=.12;
  const auto c=command(40.,0.,0.,0.,rotating);
  EXPECT_GT(c.angular.z,0.);EXPECT_GT(std::hypot(c.linear.x,c.linear.y),1e-4);
  finish(map);
}

TEST_F(PrecisionPlugin, PositionFeedbackCompensatesDriftDuringALargeFinalTurn) {
  // The failing MuJoCo run had ~0.04 m/s translation during a requested
  // pure turn. Unlike a bounded sway, this displacement accumulates.
  // Exercise the real active MPPI critics with that bias and 0.3 s delay.
  auto map=tracking();target(0.,0.,2.8);
  double x=0.,y=0.,yaw=0.,maximum_error=0.;bool reached=false;int coupled=0;
  geometry_msgs::msg::Twist measured,actuated;
  std::deque<geometry_msgs::msg::Twist> delay(3);
  for(int i=0;i<300&&!reached;++i) {
    const auto c=command(60.+i*.1,x,y,yaw,measured);
    reached=checker->isGoalReached(pose(x,y,yaw),pose(0.,0.,2.8),measured);
    coupled+=std::abs(c.angular.z)>.05&&std::hypot(c.linear.x,c.linear.y)>.01;
    delay.push_back(c);const auto request=delay.front();delay.pop_front();
    const auto follow=[](double v,double request,double step){return v+std::clamp(request-v,-step,step);};
    actuated.linear.x=follow(actuated.linear.x,request.linear.x,.03);
    actuated.linear.y=follow(actuated.linear.y,request.linear.y,.03);
    actuated.angular.z=follow(actuated.angular.z,request.angular.z,.05);
    measured=actuated;
    measured.linear.x+=.035*actuated.angular.z/.3;
    measured.linear.y-=.025*actuated.angular.z/.3;
    x+=(measured.linear.x*std::cos(yaw)-measured.linear.y*std::sin(yaw))*.1;
    y+=(measured.linear.x*std::sin(yaw)+measured.linear.y*std::cos(yaw))*.1;
    yaw+=measured.angular.z*.1;maximum_error=std::max(maximum_error,std::hypot(x,y));
  }
  EXPECT_TRUE(reached);EXPECT_LT(maximum_error,.12);EXPECT_GT(coupled,5);
  finish(map);
}
