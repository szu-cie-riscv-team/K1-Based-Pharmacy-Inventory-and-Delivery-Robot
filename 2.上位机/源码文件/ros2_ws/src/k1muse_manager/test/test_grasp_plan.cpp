#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "k1muse_manager/grasp_plan.hpp"

using namespace k1muse_manager;
namespace
{
GraspProfile profile(bool top=false)
{
  GraspProfile p;p.calibrated=true;p.minimum={.1,-.2,-.1};p.maximum={.5,.2,.4};
  p.surface_to_tcp={.01,-.005,.02};p.roll=top?0:1.5707963267948966;p.pitch=top?1.5:0;
  p.poses={{"ready",{.2,0,.18,0,0}},{"carry",{.2,0,.18,0,0}}};
  p.pick={{"open",ArmStepKind::Open,""},{"ready",ArmStepKind::Pose,"ready"},
    {"approach",ArmStepKind::Pose,"approach"},{"contact",ArmStepKind::Pose,"contact"},{"grip",ArmStepKind::Grip,""}};
  p.exit={{"retract",ArmStepKind::Pose,top?"lifted":"approach"},{"carry",ArmStepKind::Pose,"carry"}};
  return p;
}
TEST(GraspPlan, TopPreservesExactAnchor)
{
  auto p=profile(true);Point3 tcp;ASSERT_TRUE(surface_to_tcp({.25,.015,-.04},p,tcp));
  EXPECT_NEAR(tcp[0],.26,1e-9);EXPECT_NEAR(tcp[1],.01,1e-9);EXPECT_NEAR(tcp[2],-.02,1e-9);
  GraspPlan plan;std::string error;ASSERT_TRUE(make_top_grasp_plan(tcp,p,plan,error))<<error;
  EXPECT_FLOAT_EQ(plan.pick[3].goal.x,.26f);EXPECT_FLOAT_EQ(plan.pick[3].goal.z,-.02f);
  EXPECT_FLOAT_EQ(plan.pick[2].goal.z,.03f);EXPECT_FLOAT_EQ(plan.exit[0].goal.z,.03f);
  EXPECT_EQ(plan.pick.back().goal.command,ArmGoal::GRIP);
}
TEST(GraspPlan, FrontRetreatUsesSameAttemptAndNoMountOffset)
{
  auto p=profile();GraspPlan plan;std::string e;
  ASSERT_TRUE(make_front_grasp_plan({.30,.02,.10},p,plan,e))<<e;
  EXPECT_FLOAT_EQ(plan.pick[3].goal.x,.30f);EXPECT_FLOAT_EQ(plan.pick[2].goal.x,.25f);
  EXPECT_FLOAT_EQ(plan.exit[0].goal.x,plan.pick[2].goal.x);
  EXPECT_FLOAT_EQ(plan.exit[0].goal.y,plan.pick[2].goal.y);
}
TEST(GraspPlan, RejectsMissingGripUnsafeExitAndInvalidGeometry)
{
  auto p=profile();GraspPlan plan;std::string e;
  p.pick.pop_back();EXPECT_FALSE(validate_grasp_profile(p,e));
  p=profile();p.exit.insert(p.exit.begin(),{"bad_open",ArmStepKind::Open,""});
  EXPECT_FALSE(validate_grasp_profile(p,e));
  p=profile();EXPECT_FALSE(make_top_grasp_plan({.3,0,.39},p,plan,e));
  EXPECT_FALSE(make_front_grasp_plan({std::numeric_limits<double>::quiet_NaN(),0,.1},p,plan,e));
}
TEST(GraspProfile, RejectsDuplicateIdsUnknownPosesAndInvalidContactOrderAtLoadBoundary)
{
  auto p=profile();std::string error;
  ASSERT_TRUE(validate_grasp_profile(p,error));
  p.exit[0].id=p.pick[0].id;EXPECT_FALSE(validate_grasp_profile(p,error));
  p=profile();p.pick[2].target="missing";EXPECT_FALSE(validate_grasp_profile(p,error));
  p=profile();p.pick.insert(p.pick.end()-1,{"wrong_last_pose",ArmStepKind::Pose,"ready"});
  EXPECT_FALSE(validate_grasp_profile(p,error));
}
TEST(GraspPlan, SupportsNamedExtraPoseWithoutChangingExecutor)
{
  auto p=profile();p.poses["relief"]={.24,0,.15,0,0};
  p.exit.insert(p.exit.begin(),{"relief",ArmStepKind::Pose,"relief"});
  GraspPlan plan;std::string e;ASSERT_TRUE(make_front_grasp_plan({.3,0,.1},p,plan,e))<<e;
  EXPECT_EQ(plan.exit.size(),3u);
}
TEST(GraspPlan, WorkspaceRejectionReportsRequestedPointsAndBounds)
{
  auto p=profile();p.maximum[0]=.365;GraspPlan plan;std::string error;
  EXPECT_FALSE(make_front_grasp_plan({.41,.02,.1},p,plan,error));
  EXPECT_NE(error.find("tcp=[0.41,0.02,0.1]"),std::string::npos);
  EXPECT_NE(error.find("approach=[0.36,0.02,0.1]"),std::string::npos);
  EXPECT_NE(error.find("max=[0.365,0.2,0.4]"),std::string::npos);
}
GraspProfile ik_profile()
{
  auto p=profile();p.minimum={.099247,-.3,-.10552};p.maximum={.364979,.3,.440926};
  p.approach_m=.04;p.poses["ready"]={.24,0,.18,p.roll,p.pitch};
  p.poses["carry"]=p.poses["ready"];return p;
}
TEST(GraspLiftIK, PreservesReachableMeasuredHeightEvenNearAGridTarget)
{
  const auto p=ik_profile();
  for(double current:{.078,.378,.061540402472019196}) {
    GraspPlan plan;std::string error;double goal=0;
    ASSERT_TRUE(choose_grasp_lift({.336218,-.035130,.10},p,current,goal,plan,error))<<error;
    EXPECT_DOUBLE_EQ(goal,current);EXPECT_DOUBLE_EQ(plan.tcp[2],.10);
  }
}
TEST(GraspLiftIK, MeasuredHeightCheckDoesNotSelectAnotherLift)
{
  const auto p=ik_profile();
  GraspPlan plan;std::string error;double goal=0;
  const Point3 measured{.336218,-.035130,.044416};
  ASSERT_TRUE(choose_grasp_lift(measured,p,.078,goal,plan,error))<<error;
  EXPECT_LT(goal,.078);
  EXPECT_FALSE(choose_grasp_lift(measured,p,.078,goal,plan,error,false));
}
TEST(GraspLiftIK, AlcoholFrontPickLeavesEightMillimetresOnRecordedFrames)
{
  const auto p=ik_profile();
  const Point3 tcp[]={{.342269,-.004099,.037351},{.341433,-.004439,.066047},{.341450,-.004035,.068677}};
  const double current[]={.079571,.046566,.041515},expected[]={.035,.030,.030};
  GraspPlan plan;std::string error;double goal;
  for(int i=0;i<3;++i) {
    ASSERT_TRUE(choose_grasp_lift(tcp[i],p,current[i],goal,plan,error,true,.008))<<error;
    EXPECT_NEAR(goal,expected[i],1e-7);
    for(double z:{goal-.008,goal+.008}) {
      auto measured=tcp[i];measured[2]+=current[i]-z;
      double exact;
      EXPECT_TRUE(choose_grasp_lift(measured,p,z,exact,plan,error,false))<<error;
    }
  }
}
TEST(GraspLiftIK, PrefersHeightThatLeavesRoomForLiftArrivalError)
{
  const auto p=ik_profile();
  const Point3 tcp{.336218,-.035130,.044416};
  constexpr double current=.378, margin=.003;
  GraspPlan plan;std::string error;double nearest=0, goal=0;
  ASSERT_TRUE(choose_grasp_lift(tcp,p,current,nearest,plan,error))<<error;
  ASSERT_TRUE(choose_grasp_lift(tcp,p,current,goal,plan,error,true,margin))<<error;
  for(double measured:{goal-margin,goal+margin}) {
    const Point3 shifted{tcp[0],tcp[1],tcp[2]+current-measured};
    double exact=0;
    ASSERT_TRUE(choose_grasp_lift(shifted,p,measured,exact,plan,error,false))<<error;
    EXPECT_DOUBLE_EQ(exact,measured);
  }
  ASSERT_TRUE(choose_grasp_lift(tcp,p,current,goal,plan,error,true,.5))<<error;
  EXPECT_DOUBLE_EQ(goal,nearest);
}
TEST(GraspLiftIK, RecordedThirdBoxDoesNotRepeatACompletedCorrectionInsideMcuTolerance)
{
  const auto p=ik_profile();
  // Logged surface + [.025,0,.020]; the MCU repeatedly completed .060m at .061540m.
  const Point3 measured{.3552798515797051,.00519637971646239,.05437535404462606};
  constexpr double current=.061540402472019196;
  GraspPlan plan;std::string error;double goal=0;
  ASSERT_TRUE(choose_grasp_lift(measured,p,current,goal,plan,error))<<error;
  EXPECT_GT(std::abs(goal-current),.002);
  EXPECT_NE(goal,double(.060f));
  EXPECT_DOUBLE_EQ(plan.tcp[0],measured[0]);EXPECT_DOUBLE_EQ(plan.tcp[1],measured[1]);
  // A changed-height plan remains hypothetical: the caller must move and reobserve.
  EXPECT_NEAR(plan.tcp[2],measured[2]+current-goal,1e-9);
}
TEST(GraspLiftIK, RepairsRecordedLowPreapproachWithNearestHeightAndReusesFreshPoint)
{
  const auto p=ik_profile();const Point3 measured{.336218,-.035130,.044416};
  GraspPlan plan;std::string error;double goal=0;
  ASSERT_TRUE(choose_grasp_lift(measured,p,.378,goal,plan,error))<<error;
  EXPECT_LT(goal,.378);EXPECT_GE(goal,double(.020f));EXPECT_LE(goal,double(.500f));
  const double delta=.378-goal;
  EXPECT_DOUBLE_EQ(plan.tcp[0],measured[0]);EXPECT_DOUBLE_EQ(plan.tcp[1],measured[1]);
  EXPECT_NEAR(plan.tcp[2],measured[2]+delta,1e-9);
  // A simulated exact post-lift observation must no longer request another lift.
  double repeated=0;GraspPlan reobserved;
  ASSERT_TRUE(choose_grasp_lift(plan.tcp,p,goal,repeated,reobserved,error))<<error;
  EXPECT_DOUBLE_EQ(repeated,goal);
  // Layer one follows the same selection, constrained by the physical lower stop.
  ASSERT_TRUE(choose_grasp_lift(measured,p,.078,goal,reobserved,error))<<error;
  EXPECT_LT(goal,.078);EXPECT_GE(goal,double(.020f));
}
TEST(GraspLiftIK, RejectsUnrepairableXAndUnreachableNamedExit)
{
  auto p=ik_profile();GraspPlan plan;std::string error;double goal=0;
  EXPECT_FALSE(choose_grasp_lift({.50,0,.10},p,.378,goal,plan,error));
  EXPECT_NE(error.find("contact/approach outside grasp region"),std::string::npos);
  p.poses["carry"]={.36,.29,.43,p.roll,p.pitch};
  EXPECT_FALSE(choose_grasp_lift({.336218,-.035130,.10},p,.378,goal,plan,error));
  EXPECT_NE(error.find("step=carry"),std::string::npos);
}
TEST(GraspLiftIK, ObservationAllowancePreservesMeasuredTcpAndStillRequiresFullIK)
{
  auto p=ik_profile();const Point3 measured{.365071589,-.010656739,.047940112};
  GraspPlan plan;std::string error;double goal=0;
  EXPECT_FALSE(make_front_grasp_plan(measured,p,plan,error)); // Manual branch stays exact.
  ASSERT_TRUE(choose_grasp_lift(measured,p,.051515151,goal,plan,error))<<error;
  EXPECT_DOUBLE_EQ(plan.tcp[0],measured[0]);EXPECT_DOUBLE_EQ(plan.tcp[1],measured[1]);
  EXPECT_FALSE(choose_grasp_lift({p.maximum[0]+.0021,0,.10},p,.10,goal,plan,error));
  // Even a point inside the expanded rectangle cannot bypass real IK/hard limits.
  p.poses["carry"]={.36,.29,.43,p.roll,p.pitch};
  EXPECT_FALSE(choose_grasp_lift(measured,p,.051515151,goal,plan,error));
}

TEST(ArmPosition, TopBoundaryNeedsRoomBeforePickOrPlace)
{
  EXPECT_FALSE(reachable_combo({.310,0,-.04},false));
  EXPECT_TRUE(reachable_combo({.300,0,-.04},false));
  for(auto cmd:{ArmGoal::TOP_PICK_HOLD,ArmGoal::TOP_PLACE_FROM_RIGHT}) {
    auto a=choose_arm_position(cmd,{.31,0,-.04},ik_profile(),.10,.05,0,0,.005,0,false);
    ASSERT_TRUE(a);EXPECT_GT(a->lift,.10);
    EXPECT_TRUE(reachable_combo({.31,0,-.04+.10-a->lift},false));
  }
}
TEST(ArmPosition, PlatformUsesFullLiftRangeButKeepsBaseLimits)
{
  const auto p=ik_profile();
  constexpr double lift=.1795707047;
  const auto pick=[&](double x,double back,double forward) {
    return choose_arm_position(ArmGoal::MOVE_POSE,{x+.025,0,-.04},p,lift,.05,back,forward,.01,.003,true);
  };
  const auto near=pick(.27,.05,0);
  ASSERT_TRUE(near);
  EXPECT_LE(near->forward,-.02);EXPECT_GE(near->forward,-.05);
  EXPECT_LT(near->lift,lift-.05);
  EXPECT_FALSE(pick(.27,.01,0));
  EXPECT_FALSE(pick(.35,.05,.015));
  const auto far=pick(.35,.05,.025);
  ASSERT_TRUE(far);
  EXPECT_NEAR(far->forward,.02,1e-8);EXPECT_LT(far->lift,lift-.05);
  EXPECT_FALSE(pick(.41,.05,.20));
}
TEST(ArmPosition, FrontPickUsesBaseWhenLiftAloneCannotFixX)
{
  auto a=choose_arm_position(ArmGoal::MOVE_POSE,{.38,0,.10},ik_profile(),.10,.05,0,.05,.005,0,false);
  ASSERT_TRUE(a);EXPECT_GT(a->forward,0);
}
TEST(ArmPosition, ShelfPrefersConfiguredPoseAndRejectExcludesIt)
{
  const auto p=ik_profile();
  const auto cmd=ArmGoal::FRONT_PLACE_FROM_LEFT;
  const auto first=choose_arm_position(cmd,{.41,0,.05},p,.353,.03,.03,.03,.01,.003,false);
  ASSERT_TRUE(first);EXPECT_EQ(first->forward,0);EXPECT_DOUBLE_EQ(first->lift,.353);
  const auto retry=choose_arm_position(cmd,{.41,0,.05},p,.353,.03,.03,.03,.01,.003,true);
  ASSERT_TRUE(retry);EXPECT_EQ(retry->forward,0);EXPECT_GT(std::abs(retry->lift-.353),.002);
}
TEST(ArmPosition, BaseCorrectionRequiresRoomAndPreservesTheShelfPoint)
{
  const auto p=ik_profile();
  const auto cmd=ArmGoal::FRONT_PLACE_FROM_HOLD;
  EXPECT_FALSE(choose_arm_position(cmd,{.49,0,.05},p,.353,.03,.03,0,.01,0,false));
  const auto result=choose_arm_position(cmd,{.49,0,.05},p,.353,.03,.03,.03,.01,0,false);
  ASSERT_TRUE(result);EXPECT_GE(result->forward,.02);EXPECT_LE(result->forward,.03);
  EXPECT_FALSE(choose_arm_position(cmd,{.70,0,.05},p,.353,.03,.03,.03,.01,0,false));
}
TEST(ArmPosition, RejectedPickAndDeliveryDoNotReplayIdenticalCoordinates)
{
  const auto p=ik_profile();
  for(const auto cmd:{ArmGoal::MOVE_POSE,ArmGoal::TOP_PICK_HOLD,ArmGoal::TOP_PLACE_FROM_RIGHT}) {
    const auto point=cmd==ArmGoal::MOVE_POSE?Point3{.336,0,.10}:Point3{.31,0,-.04};
    const auto retry=choose_arm_position(cmd,point,p,.10,.03,.03,0,.01,0,true);
    ASSERT_TRUE(retry);EXPECT_EQ(retry->forward,0);EXPECT_GT(std::abs(retry->lift-.10),.002);
  }
}
}
