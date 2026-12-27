#include "k1muse_manager/grasp_plan.hpp"

#include "k1muse_manager/warehouse_config.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

extern "C" {
#include "so101_algorithm.h"
#include "mdl_so101_arm_config.h"
}

namespace k1muse_manager
{
namespace
{
using Joints = std::array<float, SO101_ACTIVE_JOINT_COUNT>;
// MCU mdl_lift_config.h::LIFT_REACHED_EPS_M; corrections inside this band may not move.
constexpr double kLiftReachedToleranceM = .002;

constexpr float kInsetM=.002f;
constexpr float kJointInsetRad=.01f;

std::array<double,100> lift_candidates(double current_lift, bool allow_height_change)
{
  // The measured height is always tested first. Remaining candidates are legal
  // protocol heights, ordered by movement; corrections must exceed MCU arrival tolerance.
  std::array<double, 100> heights{};
  heights[0] = current_lift;
  if(allow_height_change) {
    for (unsigned i = 0; i <= 98; ++i) {heights[i + 1] = double(float(.005 + i * .005));}
    std::sort(heights.begin() + 1, heights.end(), [current_lift](double a, double b) {
      const double da = std::abs(a - current_lift), db = std::abs(b - current_lift);
      return da == db ? a < b : da < db;
    });
  }
  return heights;
}

bool solve_pose(
  const robot_pose_target_t & pose, Joints & seed, so101_pose_branch_t & branch)
{
  // Keep the firmware limits intact and reserve a small margin on the host.
  const auto & p = pose.position;
  const float radius = std::hypot(p.x, p.y);
  if (p.x < SO101_ARM_WORKSPACE_X_MIN_M+kInsetM || p.x > SO101_ARM_WORKSPACE_X_MAX_M-kInsetM ||
    p.y < SO101_ARM_WORKSPACE_Y_MIN_M+kInsetM || p.y > SO101_ARM_WORKSPACE_Y_MAX_M-kInsetM ||
    p.z < SO101_ARM_WORKSPACE_Z_MIN_M+kInsetM || p.z > SO101_ARM_WORKSPACE_Z_MAX_M-kInsetM ||
    radius < SO101_ARM_WORKSPACE_R_MIN_M+kInsetM || radius > SO101_ARM_WORKSPACE_R_MAX_M-kInsetM)
  {return false;}
  Joints result{};
  robot_ik_info_t info{};
  if (so101_pose_ik_branch(&pose, seed.data(), nullptr, branch, result.data(), &info) != ROBOT_OK ||
    info.position_error_m > SO101_ARM_REACH_IK_TOLERANCE_M ||
    info.joint_limit_margin_rad < SO101_ARM_REACH_HARD_LIMIT_MARGIN_RAD+kJointInsetRad)
  {return false;}
  seed = result;
  branch = static_cast<so101_pose_branch_t>(info.solution_branch);
  return true;
}

// The gross box exceeds the real reach. Probe farther out without changing the goal.
bool outward_room(robot_pose_target_t pose, Joints seed, so101_pose_branch_t branch)
{
  auto & p=pose.position;
  const float scale=1.f+kInsetM/std::hypot(p.x,p.y);
  p.x*=scale;p.y*=scale;
  return solve_pose(pose,seed,branch);
}

bool solve_line(const robot_pose_target_t & start, const robot_pose_target_t & end, Joints & seed)
{
  const auto & a=start.position;
  const auto & b=end.position;
  const float dx=b.x-a.x,dy=b.y-a.y,dz=b.z-a.z;
  const unsigned n=std::max(unsigned(SO101_ARM_MOTION_PREFLIGHT_MIN_SAMPLES),
    unsigned(std::ceil(std::hypot(dx,dy,dz)/SO101_ARM_MOTION_PREFLIGHT_STEP_M)));
  auto branch=SO101_POSE_BRANCH_ANY;
  for(unsigned i=0;i<=n;++i) {
    const float t=float(i)/n;
    const robot_pose_target_t sample{{a.x+t*dx,a.y+t*dy,a.z+t*dz},
      start.roll_rad+t*(end.roll_rad-start.roll_rad),start.pitch_rad+t*(end.pitch_rad-start.pitch_rad)};
    if(!solve_pose(sample,seed,branch) || ((i==0 || i==n) && !outward_room(sample,seed,branch))) {return false;}
  }
  return true;
}

}  // namespace

// Only target-relative legs change with base/lift. Fixed tray moves remain in firmware.
bool reachable_combo(const Point3 & tcp, bool front)
{
  constexpr float half_pi=1.57079633f;
  const auto pose=[&](double dx,double dz) {
    return robot_pose_target_t{{float(tcp[0]+dx),float(tcp[1]),float(tcp[2]+dz)},
      front?half_pi:0.f,front?0.f:half_pi};
  };
  Joints seed{SO101_ARM_HOME_JOINT_1_RAD,SO101_ARM_HOME_JOINT_2_RAD,
    SO101_ARM_HOME_JOINT_3_RAD,SO101_ARM_HOME_JOINT_4_RAD,SO101_ARM_HOME_JOINT_5_RAD};
  const auto contact=pose(0,0);
  if(!front) {
    const auto above=pose(0,.05);
    return solve_line(above,contact,seed) && solve_line(contact,above,seed);
  }
  const auto insert=pose(0,kFrontSetDownM);
  return solve_line(pose(-kFrontInsertM,kFrontSetDownM),insert,seed) &&
    solve_line(insert,contact,seed) && solve_line(contact,pose(-kFrontInsertM,0),seed);
}

namespace
{
bool reachable_plan(const GraspPlan & plan, const Pose5 & ready, std::string & error)
{
  Joints seed{SO101_ARM_HOME_JOINT_1_RAD, SO101_ARM_HOME_JOINT_2_RAD,
    SO101_ARM_HOME_JOINT_3_RAD, SO101_ARM_HOME_JOINT_4_RAD, SO101_ARM_HOME_JOINT_5_RAD};
  robot_pose_target_t previous{{float(ready[0]), float(ready[1]), float(ready[2])},
    float(ready[3]), float(ready[4])};
  auto branch = SO101_POSE_BRANCH_ANY;
  if (!solve_pose(previous, seed, branch)) {error = "IK unreachable ready pose"; return false;}
  for (const auto * sequence : {&plan.pick, &plan.exit}) {
    for (const auto & step : *sequence) {
      const auto & g = step.goal;
      if (g.command != ArmGoal::MOVE_POSE) {continue;}
      const robot_pose_target_t target{{g.x, g.y, g.z}, g.roll, g.pitch};
      mat4f_t fk{};
      if (so101_fk_compute(seed.data(), &fk) != ROBOT_OK) {error = "IK seed FK failed"; return false;}
      const robot_pose_target_t start{{fk.m[0][3], fk.m[1][3], fk.m[2][3]},
        seed[SO101_JOINT_WRIST_ROLL], seed[SO101_JOINT_SHOULDER_LIFT] +
        seed[SO101_JOINT_ELBOW_FLEX] + seed[SO101_JOINT_WRIST_FLEX]};
      const float dx = g.x - start.position.x, dy = g.y - start.position.y;
      const float dz = g.z - start.position.z;
      const float horizontal = std::hypot(dx, dy), distance = std::hypot(horizontal, dz);
      constexpr float tau = 6.2831853071795864769f;
      const bool cartesian = horizontal >= SO101_ARM_HORIZONTAL_MIN_DISTANCE_M &&
        distance <= SO101_ARM_HORIZONTAL_MAX_DISTANCE_M &&
        std::abs(dz) <= horizontal * SO101_ARM_HORIZONTAL_MAX_VERTICAL_RATIO &&
        std::abs(std::remainder(g.roll - previous.roll_rad, tau)) <= SO101_ARM_HORIZONTAL_ORIENTATION_EPS_RAD &&
        std::abs(std::remainder(g.pitch - previous.pitch_rad, tau)) <= SO101_ARM_HORIZONTAL_ORIENTATION_EPS_RAD;
      branch = SO101_POSE_BRANCH_ANY;
      if (cartesian) {
        if(!solve_line(start,target,seed)) {
          error = "IK unreachable Cartesian step=" + step.id; return false;
        }
      } else if (!solve_pose(target, seed, branch) || !outward_room(target,seed,branch)) {
        error = "IK unreachable pose step=" + step.id; return false;
      }
      previous = target;
    }
  }
  return true;
}
}  // namespace

std::optional<ArmPosition> choose_arm_position(
  uint8_t command, Point3 tcp, const GraspProfile & profile, double lift,
  double range, double backward, double forward, double tolerance, double lift_margin,
  bool rejected, bool center_laterally)
{
  auto window=profile;
  if(command==ArmGoal::MOVE_POSE && profile.align_lift) {
    for(size_t j=0;j<3;++j) {
      window.minimum[j]-=kGraspObservationToleranceM;
      window.maximum[j]+=kGraspObservationToleranceM;
    }
  }
  const auto feasible=[&](double dx,double dy,double z) {
    if(z<kLiftMinM || z>kLiftMaxM) {return false;}
    const Point3 point{tcp[0]-dx,tcp[1]-dy,tcp[2]+lift-z};
    if(command!=ArmGoal::MOVE_POSE) {
      return reachable_combo(point,command>=ArmGoal::FRONT_PLACE_FROM_HOLD);
    }
    GraspPlan plan;
    std::string error;
    return make_front_grasp_plan(point,window,plan,error) &&
      reachable_plan(plan,profile.poses.at("ready"),error);
  };
  // Search in memory, never move the robot through candidate poses.
  constexpr double step=.005;
  const bool change_lift=command!=ArmGoal::MOVE_POSE || profile.align_lift;
  const auto heights=lift_candidates(lift,change_lift);
  const int count=int(std::floor(range/step+1e-9));
  for(int x=0;x<=count;++x) {
    if(x && x*step<2*tolerance) {continue;}
    // At the delivery platform a lateral correction also brings side targets closer.
    for(int direction:{0,-1,1}) {
      if(!x && direction!=0) {continue;}
      if(x && !direction && (!center_laterally || x*step>std::abs(tcp[1]))) {continue;}
      const double dx=direction*x*step;
      const double dy=direction?0.:std::copysign(x*step,tcp[1]);
      if(dx < -backward || dx>forward) {continue;}
      std::optional<ArmPosition> fallback;
      for(size_t i=0;i<(change_lift?heights.size():1);++i) {
        if(!i && !x && rejected) {continue;}
        const double z=std::clamp(heights[i],kLiftMinM,kLiftMaxM);
        if(i && std::abs(z-lift)<=kLiftReachedToleranceM) {continue;}
        if(!feasible(dx,dy,z)) {continue;}
        if(!lift_margin || (feasible(dx,dy,z-lift_margin) && feasible(dx,dy,z+lift_margin))) {
          return ArmPosition{dx,z,dy};
        }
        if(!fallback) {fallback=ArmPosition{dx,z,dy};}
      }
      if(fallback) {return fallback;}
    }
  }
  return std::nullopt;
}

bool choose_grasp_lift(
  const Point3 & tcp, const GraspProfile & profile, double current_lift,
  double & lift_goal, GraspPlan & plan, std::string & error, bool allow_height_change,
  double lift_margin)
{
  if (!profile.align_lift) {
    lift_goal=current_lift;
    return make_front_grasp_plan(tcp,profile,plan,error) &&
      reachable_plan(plan,profile.poses.at("ready"),error);
  }
  if (!finite_point(tcp) || !std::isfinite(current_lift) ||
    current_lift < .003 || current_lift > .497)
  {error = "invalid target/current lift for IK selection"; return false;}
  // Preserve measured TCP and firmware limits. Only relax the old reference
  // rectangle; every accepted pose/path must still pass reachable_plan().
  auto observed_profile = profile;
  for (size_t i = 0; i < 3; ++i) {
    observed_profile.minimum[i] -= kGraspObservationToleranceM;
    observed_profile.maximum[i] += kGraspObservationToleranceM;
  }
  const auto heights=lift_candidates(current_lift,allow_height_change);
  std::string current_error;
  GraspPlan fallback;
  double fallback_height=0;
  const auto feasible_at=[&](double height, GraspPlan & candidate) {
    const Point3 shifted{tcp[0], tcp[1], tcp[2]+(current_lift-height)};
    return make_front_grasp_plan(shifted, observed_profile, candidate, error) &&
      reachable_plan(candidate, profile.poses.at("ready"), error);
  };
  for (size_t i=0;i<(allow_height_change?heights.size():1);++i) {
    const double height=heights[i];
    // Test the actual measured height unchanged first. Never plan a correction
    // whose assumed Z change the MCU can accept without actually moving.
    if(i>0 && std::abs(height-current_lift)<=kLiftReachedToleranceM) {continue;}
    GraspPlan candidate;
    if(!feasible_at(height,candidate)) {
      if(i==0) {current_error=error;}
      continue;
    }
    GraspPlan edge;
    if(i==0 || lift_margin==0 ||
      (height-lift_margin>=.003 && height+lift_margin<=.497 &&
        feasible_at(height-lift_margin,edge) && feasible_at(height+lift_margin,edge))) {
      lift_goal = height; plan = std::move(candidate); error.clear(); return true;
    }
    if(fallback_height==0) {fallback_height=height;fallback=std::move(candidate);}
  }
  if(fallback_height!=0) {
    lift_goal=fallback_height;plan=std::move(fallback);error.clear();return true;
  }
  if(!allow_height_change) {
    error="grasp unreachable at measured lift: "+current_error;
    return false;
  }
  error = "no IK-feasible lift in 0.005..0.495m (5mm grid); current: " + current_error;
  return false;
}
}  // namespace k1muse_manager
