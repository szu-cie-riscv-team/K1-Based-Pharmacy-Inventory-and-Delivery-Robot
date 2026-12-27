#include "k1muse_manager/task_manager_node_impl.hpp"

#include <algorithm>
#include <cmath>

namespace k1muse_manager
{
void TaskManagerNode::adjust_arm_position(
  uint8_t command, const Point3 & tcp, Phase resume)
{
  auto t=active_;
  auto & a=t->adjust;
  a.resume=resume;
  const auto & pose=odom_->pose.pose;
  a.x=pose.position.x;a.y=pose.position.y;
  a.yaw=2*std::atan2(pose.orientation.z,pose.orientation.w);
  a.lift=lift_status_->current_z;
  const auto & limits=config_.approach;
  double back=limits.max_step,forward=limits.max_step;
  if(a.resume==Phase::RestockPlace) {
    const auto & r=*t->restock;
    const double distance=(r.ox-a.x)*std::cos(r.yaw)+(r.oy-a.y)*std::sin(r.yaw);
    const double camera=distance-(*config_.geometry.camera_xy)[0];
    back=config_.observation_distance-camera;
    forward=camera-limits.shelf_clearance;
  } else if(t->delivery_run || t->restock) {
    forward=0;
    if(!t->delivery_run) {
      // Project the current optical centre onto the anchored platform normal.
      const auto & r=*t->restock;
      const auto & xy=*config_.geometry.camera_xy;
      const double angle=a.yaw-r.yaw;
      const double distance=(r.ox-a.x)*std::cos(r.yaw)+(r.oy-a.y)*std::sin(r.yaw)
        -xy[0]*std::cos(angle)+xy[1]*std::sin(angle);
      forward=distance-restock_config_.min_camera_to_marker-config_.position_tolerance;
    }
    back=std::min(back,config_.delivery.retreat_distance);
  } else {
    back=limits.max_travel+t->inward_offset;
    forward=t->approach_limit-t->inward_offset;
    if(t->camera_distance) {
      back=std::min(back,limits.max_distance-*t->camera_distance);
      forward=std::min(forward,*t->camera_distance-limits.min_distance);
    }
  }
  const bool pick=resume==Phase::Grasp;
  a.precise=arm_status_->extended && command>=ArmGoal::FRONT_PLACE_FROM_HOLD &&
    command<=ArmGoal::FRONT_PICK_PLACE_RIGHT;
  const Point3 reference=a.precise?kCarryFrontTcp:pick?profile().preferred_tcp:
    command>=ArmGoal::FRONT_PLACE_FROM_HOLD?Point3{.358,0,.092}:Point3{.31,0,-.04};
  const double tolerance=a.precise?std::min(config_.position_tolerance,kCarryFrontPositionToleranceM):
    config_.position_tolerance;
  double dx=std::clamp(tcp[0]-reference[0],-std::clamp(back,0.,limits.max_step),
    std::clamp(forward,0.,limits.max_step));
  double lateral=a.precise || resume==Phase::DeliveryUnload?
    std::clamp(tcp[1]-reference[1],-limits.max_step,limits.max_step):0.;
  const double distance=std::hypot(dx,lateral);
  if(distance>limits.max_step) {
    const double scale=limits.max_step/distance;
    dx*=scale;lateral*=scale;
  }
  const double z=pick && !profile().align_lift?a.lift:
    std::clamp(a.lift+tcp[2]-reference[2],kLiftMinM,kLiftMaxM);
  if(std::hypot(dx,lateral)<=tolerance && std::abs(z-a.lift)<=.002) {
    fail("no effective ARM TCP adjustment: "+Json(tcp).dump());return;
  }
  a.target={dx,z,lateral};
  if(!a.origin) {a.origin.emplace(decltype(a.origin)::value_type{a.x,a.y,a.yaw,a.lift});}
  ++a.count;
  motion_inhibited_=false;
  enter(Phase::ArmAdjust,"arm_adjust");
  event("arm_adjust","tcp_m="+Json(tcp).dump()+" forward_m="+std::to_string(dx)+
    " lateral_m="+std::to_string(lateral)+" lift_m="+std::to_string(z));
  advance_business();
}

void TaskManagerNode::restore_arm_position(Phase next)
{
  auto & a=active_->adjust;
  if(!a.origin) {return;}
  const auto & pose=odom_->pose.pose;
  a.x=pose.position.x;a.y=pose.position.y;
  a.yaw=2*std::atan2(pose.orientation.z,pose.orientation.w);
  a.lift=lift_status_->current_z;
  const double dx=a.origin->x-a.x,dy=a.origin->y-a.y;
  // Keep the measured lift position when it never moved, including the home position.
  if(std::abs(a.origin->lift-a.lift)>.002) {
    a.origin->lift=std::clamp(a.origin->lift,kLiftMinM,kLiftMaxM);
  }
  a.target={dx*std::cos(a.yaw)+dy*std::sin(a.yaw),a.origin->lift,
    -dx*std::sin(a.yaw)+dy*std::cos(a.yaw)};
  a.resume=next;
  a.returning=true;
  a.turn=warehouse_wrap(a.origin->yaw-a.yaw);
  if(std::hypot(dx,dy)<=config_.position_tolerance && std::abs(a.turn)<=config_.yaw_tolerance &&
    std::abs(a.target.lift-a.lift)<=.002) {
    a={};active_->arm_retried=false;return;
  }
  enter(Phase::ArmAdjust,"arm_restore");
}

void TaskManagerNode::advance_arm_adjust()
{
  auto t=active_;
  auto & a=t->adjust;
  if(a.target.forward!=0 || a.target.lateral!=0 || a.turn!=0) {
    double dx=a.target.forward*std::cos(a.yaw)-a.target.lateral*std::sin(a.yaw);
    double dy=a.target.forward*std::sin(a.yaw)+a.target.lateral*std::cos(a.yaw);
    double turn=a.turn;
    if(a.returning) {
      const auto & p=odom_->pose.pose;
      dx=a.origin->x-p.position.x;dy=a.origin->y-p.position.y;
      turn=warehouse_wrap(a.origin->yaw-2*std::atan2(p.orientation.z,p.orientation.w));
    }
    const double distance=std::hypot(dx,dy);
    const double cap=a.returning?.5:config_.approach.max_step;
    const double scale=distance>cap?cap/distance:1.;
    a.target.forward=distance>cap?distance-cap:0.;
    a.target.lateral=a.turn=0.;
    const auto purpose=t->restock || t->delivery_run?LocalPurpose::Qr:LocalPurpose::Approach;
    const double tolerance=a.precise && !a.returning?kCarryFrontPositionToleranceM:config_.position_tolerance;
    if(distance>std::min(config_.position_tolerance,tolerance) || std::abs(turn)>config_.yaw_tolerance) {
      start_local(dx*scale,dy*scale,Phase::ArmAdjust,turn,purpose,tolerance);return;
    }
  }
  if(std::abs(a.target.lift-a.lift)>.002) {
    const double z=a.target.lift;
    a.target.lift=a.lift;
    send_lift(z,Phase::ArmAdjust);return;
  }
  const auto & pose=odom_->pose.pose;
  const double yaw=2*std::atan2(pose.orientation.z,pose.orientation.w);
  const double dx=pose.position.x-a.x,dy=pose.position.y-a.y,dz=a.lift-lift_status_->current_z;
  const double tolerance=a.precise?std::min(config_.position_tolerance,kCarryFrontPositionToleranceM):
    config_.position_tolerance;
  if(!a.returning && std::hypot(dx,dy)<=tolerance && std::abs(dz)<=.002) {
    fail("ARM adjustment produced no effective motion");return;
  }
  if(a.returning && (std::hypot(pose.position.x-a.origin->x,pose.position.y-a.origin->y)>config_.position_tolerance ||
    std::abs(warehouse_wrap(yaw-a.origin->yaw))>config_.yaw_tolerance ||
    std::abs(lift_status_->current_z-a.origin->lift)>.002)) {
    fail("ARM adjustment origin not restored");return;
  }
  const auto shifted=[&](Point3 p) {
    // arm_base lies 30.406 mm forward of the chassis yaw axis.
    constexpr double origin=.030406;
    const double x=std::cos(a.yaw)*(p[0]+origin)-std::sin(a.yaw)*p[1]-dx;
    const double y=std::sin(a.yaw)*(p[0]+origin)+std::cos(a.yaw)*p[1]-dy;
    return Point3{std::cos(yaw)*x+std::sin(yaw)*y-origin,-std::sin(yaw)*x+std::cos(yaw)*y,p[2]+dz};
  };
  if(a.resume==Phase::DeliveryUnload) {
    auto & d=*t->delivery_run;
    for(auto i=d.index;i<d.sources.size();++i) {d.targets[d.sources[i]]=shifted(d.targets[d.sources[i]]);}
  } else if(a.resume==Phase::Grasp) {
    const auto tcp=shifted(t->plan.tcp);
    auto & goal=t->plan.pick.front().goal;
    t->plan.tcp=tcp;
    goal.x=tcp[0];goal.y=tcp[1];goal.z=tcp[2];
    goal.expected_lift_z_m=lift_status_->current_z;
  }
  // RestockPlace recomputes the original shelf point from actual odom and lift.
  const auto next=a.resume;
  if(a.returning) {a={};t->arm_retried=false;}
  enter(next,phase_name(next));advance_business();
}
}  // namespace k1muse_manager
