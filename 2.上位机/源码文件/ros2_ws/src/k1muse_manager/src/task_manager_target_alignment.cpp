#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <algorithm>

namespace k1muse_manager
{
bool TaskManagerNode::depth_alignment(
  const Point3 & surface, DepthAlignment & result, std::string & error, bool lateral_only) const
{
  const auto & t=*active_;const auto & approach=config_.approach;Point3 tcp;
  if(!t.camera_from_arm || !surface_to_tcp(surface,profile(),tcp)) {
    error="invalid target/camera transform for depth alignment";return false;
  }
  const auto & transform=*t.camera_from_arm;const auto & q=transform.rotation;const auto & p=transform.translation;
  const auto optical=tf2::Matrix3x3(tf2::Quaternion(q.x,q.y,q.z,q.w))*
    tf2::Vector3(surface[0],surface[1],surface[2])+tf2::Vector3(p.x,p.y,p.z);
  result.distance=optical.z();result.lateral=optical.x();
  if(!std::isfinite(result.distance) || !std::isfinite(result.lateral) || result.distance<=0) {
    error="invalid camera forward depth";return false;
  }
  if(lateral_only) {
    if(std::abs(result.lateral)<=approach.lateral_tolerance) {return true;}
    const auto & pos=odom_->pose.pose.position;
    const double offset=(pos.x-t.shelf_odom_x)*t.right_x+(pos.y-t.shelf_odom_y)*t.right_y;
    const double limit=*t.target.fetch->search_max_m;
    const double upper=t.right_reached?t.right_limit_m:limit;
    const double step=std::clamp(result.lateral*t.camera_right_sign,
      std::max(-.5,std::min(0.,-limit-offset)),std::min(.5,std::max(0.,upper-offset)));
    if(std::abs(step)<=config_.position_tolerance) {
      error="shelf lateral centering blocked: camera_right_m="+std::to_string(result.lateral)+
        " offset_m="+std::to_string(offset);
      return false;
    }
    result.dx=step*t.right_x;result.dy=step*t.right_y;
    return true;
  }
  const bool carry_front=t.target.fetch->grasp=="front" && arm_status_->extended;
  if(t.target.fetch->grasp=="top" || carry_front) {
    const auto & preferred=carry_front?kCarryFrontTcp:profile().preferred_tcp;
    const auto & cr=*config_.geometry.camera_rotation;
    const tf2::Matrix3x3 camera_to_base(tf2::Quaternion(cr[0],cr[1],cr[2],cr[3]));
    auto arm_error=tf2::Vector3(tcp[0]-preferred[0],tcp[1]-preferred[1],0);
    if(carry_front) {
      if(tcp[0]>=kCarryFrontMin[0] && tcp[0]<=kCarryFrontMax[0] &&
        tcp[1]>=kCarryFrontMin[1] && tcp[1]<=kCarryFrontMax[1]) {arm_error.setZero();}
    } else {
      if(std::abs(arm_error.x())<=config_.position_tolerance) {arm_error.setX(0);}
      if(std::abs(arm_error.y())<=config_.position_tolerance) {arm_error.setY(0);}
    }
    const auto base_error=camera_to_base*tf2::Matrix3x3(tf2::Quaternion(q.x,q.y,q.z,q.w))*arm_error;
    const double yaw=2*std::atan2(odom_->pose.pose.orientation.z,odom_->pose.pose.orientation.w);
    double dx=std::cos(yaw)*base_error.x()-std::sin(yaw)*base_error.y();
    double dy=std::sin(yaw)*base_error.x()+std::cos(yaw)*base_error.y();
    const auto & pos=odom_->pose.pose.position;
    const double inward=(pos.x-t.shelf_odom_x+dx)*t.inward_x+(pos.y-t.shelf_odom_y+dy)*t.inward_y;
    const double right=(pos.x-t.shelf_odom_x+dx)*t.right_x+(pos.y-t.shelf_odom_y+dy)*t.right_y;
    const double upper=t.right_reached?t.right_limit_m:*t.target.fetch->search_max_m;
    if(inward < -approach.max_travel-config_.position_tolerance || inward>t.approach_limit+config_.position_tolerance ||
      right < -*t.target.fetch->search_max_m-config_.position_tolerance || right>upper+config_.position_tolerance) {
      error="TCP alignment outside existing shelf corridor";return false;
    }
    const double length=std::hypot(dx,dy),cap=t.approach_steps==0?.50:approach.max_step;
    if(length>cap) {dx*=cap/length;dy*=cap/length;}
    result.dx=dx;result.dy=dy;return true;
  }
  const double allowance=profile().align_lift?kGraspObservationToleranceM:0;
  const bool beyond_reach=tcp[0]>profile().maximum[0]+allowance;
  const bool depth_outside=result.distance<approach.min_distance-1e-6 || result.distance>approach.max_distance+1e-6;
  const bool lateral_outside=std::abs(result.lateral)>approach.lateral_tolerance+1e-6;
  if(!depth_outside && !lateral_outside && !beyond_reach) {return true;}
  const double minimum_step=std::max(.01,2*config_.position_tolerance);
  double forward=depth_outside?result.distance-approach.target_distance:0;
  // Move into the reference window, rather than requesting a sub-tolerance
  // correction to exactly 25cm when X is still beyond arm reach.
  if(beyond_reach && forward<tcp[0]-profile().maximum[0]) {
    forward=tcp[0]-profile().maximum[0]+minimum_step;
  }
  const auto & rotation=*config_.geometry.camera_rotation;
  const tf2::Matrix3x3 camera_rotation(tf2::Quaternion(rotation[0],rotation[1],rotation[2],rotation[3]));
  const auto base_error=camera_rotation*tf2::Vector3(lateral_outside?result.lateral:0,0,forward);
  const double yaw=2*std::atan2(odom_->pose.pose.orientation.z,odom_->pose.pose.orientation.w);
  double dx=std::cos(yaw)*base_error.x()-std::sin(yaw)*base_error.y();
  double dy=std::sin(yaw)*base_error.x()+std::cos(yaw)*base_error.y();
  double requested=std::hypot(dx,dy);
  if(requested>0 && requested<minimum_step) {dx*=minimum_step/requested;dy*=minimum_step/requested;}
  const auto & position=odom_->pose.pose.position;
  const double traveled=(position.x-t.shelf_odom_x)*t.inward_x+(position.y-t.shelf_odom_y)*t.inward_y;
  const double offset=(position.x-t.shelf_odom_x)*t.right_x+(position.y-t.shelf_odom_y)*t.right_y;
  const double upper=t.right_reached?t.right_limit_m:*t.target.fetch->search_max_m;
  const double requested_inward=dx*t.inward_x+dy*t.inward_y;
  const double requested_right=dx*t.right_x+dy*t.right_y;
  // Arrival itself can be too close. The same configured travel bound also
  // permits a measured retreat behind the initial observation line.
  const double inward=std::clamp(requested_inward,-std::max(0.0,approach.max_travel+traveled),std::max(0.0,t.approach_limit-traveled));
  const double right=std::clamp(requested_right,
    std::min(0.0,-*t.target.fetch->search_max_m-offset),std::max(0.0,upper-offset));
  dx=inward*t.inward_x+right*t.right_x;dy=inward*t.inward_y+right*t.right_y;
  const auto applied=camera_rotation.transpose()*tf2::Vector3(
    std::cos(yaw)*dx+std::sin(yaw)*dy,-std::sin(yaw)*dx+std::cos(yaw)*dy,0);
  const double remaining_depth=result.distance-applied.z(), remaining_lateral=result.lateral-applied.x();
  // Test the full remaining corridor before capping this individual leg. In
  // particular, never chase a replacement whose lateral error cannot be removed.
  const bool blocked_lateral=std::abs(remaining_lateral)>approach.lateral_tolerance+1e-6;
  const bool blocked_depth=remaining_depth<approach.min_distance-1e-6 || remaining_depth>approach.max_distance+1e-6;
  const double length=std::hypot(dx,dy),cap=t.approach_steps==0?.50:approach.max_step;
  if(blocked_lateral || blocked_depth || std::min(length,cap)<minimum_step-1e-6) {
    error=std::string("depth alignment blocked: ")+(blocked_lateral?"lateral_boundary":blocked_depth?"forward_clearance/travel":"minimum_executable_step")+
      " camera_forward_m="+std::to_string(result.distance)+" camera_right_m="+std::to_string(result.lateral)+
      " requested_inward_m="+std::to_string(requested_inward)+" available_inward_m="+std::to_string(t.approach_limit-traveled)+
      " available_retreat_m="+std::to_string(std::max(0.0,approach.max_travel+traveled))+
      " requested_right_m="+std::to_string(requested_right)+" offset_m="+std::to_string(offset)+
      " lower_m="+std::to_string(-*t.target.fetch->search_max_m)+" upper_m="+std::to_string(upper)+
      " bounded_step_m="+std::to_string(std::min(length,cap));return false;
  }
  if(length>cap) {dx*=cap/length;dy*=cap/length;}
  result.dx=dx;result.dy=dy;return true;
}
void TaskManagerNode::align_or_plan()
{
  auto t=active_;Point3 tcp;
  if(!hardware_ok() || !stopped() || !fresh(t->target_stamp,config_.observation_age) || !surface_to_tcp(t->surface,profile(),tcp)) {
    fail("target/hardware expired before grasp planning");return;
  }
  update_budgets();if(t->framing_elapsed>=config_.framing.timeout) {fail("framing budget exhausted");return;}
  const auto & pose=odom_->pose.pose;
  const double yaw=2*std::atan2(pose.orientation.z,pose.orientation.w);
  const double turn=warehouse_wrap(t->shelf_yaw-yaw);
  const bool carry_front=t->target.fetch->grasp=="front" && arm_status_->extended;
  if(!t->adjust.origin) {
    const double height=*config_.geometry.lift_zero_height_m+lift_status_->current_z+t->surface[2];
    const double tolerance=config_.position_tolerance;
    const bool below=height<t->target.height_m-tolerance;
    const bool above=std::any_of(warehouse_.targets.begin(),warehouse_.targets.end(),[&](const auto & layer) {
      return layer.shelf_id==t->target.shelf_id && layer.height_m>t->target.height_m && height>=layer.height_m;
    });
    if(below || above) {resume_fetch_search("point_outside_shelf_layer");return;}
    if(config_.approach.enabled || t->target.fetch->grasp=="top" || carry_front) {
      DepthAlignment lateral;std::string error;
      if(!depth_alignment(t->surface,lateral,error,true)) {resume_fetch_search(error);return;}
      const double target_right=(pose.position.x-t->shelf_odom_x)*t->right_x+
        (pose.position.y-t->shelf_odom_y)*t->right_y+lateral.lateral*t->camera_right_sign;
      const double upper=t->right_reached?t->right_limit_m:*t->target.fetch->search_max_m;
      if(target_right<*t->target.fetch->search_min_m-tolerance || target_right>upper+tolerance) {
        resume_fetch_search("point_outside_shelf_span");return;
      }
      DepthAlignment reachable;
      if(!depth_alignment(t->surface,reachable,error)) {resume_fetch_search(error);return;}
      t->probe_next_layer=false;
      if(lateral.dx!=0 || lateral.dy!=0) {
        t->coarse_lateral=true;
        event("grasp_lateral","camera_right_m="+std::to_string(lateral.lateral)+
          " odom_delta="+std::to_string(lateral.dx)+","+std::to_string(lateral.dy));
        start_local(lateral.dx,lateral.dy,Phase::Align,0,LocalPurpose::Approach);return;
      }
    }
    t->probe_next_layer=false;
    t->adjust.origin=decltype(t->adjust.origin)::value_type{
      pose.position.x,pose.position.y,yaw,lift_status_->current_z};
    event("grasp_alignment_origin","odom="+std::to_string(pose.position.x)+","+
      std::to_string(pose.position.y)+" yaw="+std::to_string(yaw));
  }
  if(t->target.fetch->grasp=="top" || carry_front) {
    DepthAlignment alignment;std::string error;
    if(!depth_alignment(t->surface,alignment,error)) {fail(error);return;}
    t->camera_distance=alignment.distance;t->camera_lateral=alignment.lateral;
    // Correct height before closing the distance so a high target stays in view.
    // Lift completion establishes a new observation barrier before XY alignment.
    const double dz=tcp[2]-(carry_front?kCarryFrontTcp[2]:profile().preferred_tcp[2]);
    const bool lift_needed=carry_front?(tcp[2]<kCarryFrontMin[2] || tcp[2]>kCarryFrontMax[2]):
      std::abs(dz)>config_.position_tolerance;
    if(lift_needed) {
      if(carry_front && !profile().align_lift) {fail("fixed lift outside the front TCP window");return;}
      const double goal=lift_status_->current_z+dz;
      if(goal<kLiftMinM || goal>kLiftMaxM) {fail("TCP lift unreachable");return;}
      if(++t->align_attempts>config_.max_align) {fail("lift alignment attempt limit");return;}
      send_lift(goal,Phase::Align);return;
    }
    if(alignment.dx!=0 || alignment.dy!=0 || std::abs(turn)>config_.yaw_tolerance) {
      if(alignment.dx!=0 || alignment.dy!=0) {
        if(carry_front && ++t->align_attempts>config_.max_align) {fail("front TCP alignment attempt limit");return;}
        ++t->approach_steps;
      }
      start_local(alignment.dx,alignment.dy,Phase::Align,turn,LocalPurpose::Approach,
        carry_front?kCarryFrontPositionToleranceM:0);return;
    }
    const size_t slot=t->fetched_quantity+1==t->planned_quantity?0:t->fetched_quantity==0?2:1;
    plan_pick(tcp,slot,carry_front);
    enter(Phase::Grasp,carry_front?"front_pick":"top_pick");advance_fetch();return;
  }
  if(config_.approach.enabled) {
    DepthAlignment alignment;std::string error;
    const bool feasible=depth_alignment(t->surface,alignment,error);
    t->camera_distance=alignment.distance;t->camera_lateral=alignment.lateral;
    if(!feasible) {fail(error);return;}
    if(alignment.dx!=0 || alignment.dy!=0 || std::abs(turn)>config_.yaw_tolerance) {
      // Manual-height debugging retains its exact configured region.
      const auto & p=profile();
      if(!p.align_lift && (tcp[2]<p.minimum[2] || tcp[2]>p.maximum[2])) {
        make_front_grasp_plan(tcp,p,t->plan,error);
        fail(error);return;
      }
      if(alignment.dx!=0 || alignment.dy!=0) {++t->approach_steps;}
      enter(Phase::Align,"depth_alignment");
      event("depth_alignment","camera_forward_m="+std::to_string(alignment.distance)+
        " camera_right_m="+std::to_string(alignment.lateral)+" odom_delta="+
        std::to_string(alignment.dx)+","+std::to_string(alignment.dy)+" yaw_delta="+std::to_string(turn));
      start_local(alignment.dx,alignment.dy,Phase::Align,turn,LocalPurpose::Approach);return;
    }
    event("depth_alignment_ready","camera_forward_m="+std::to_string(alignment.distance)+
      " camera_right_m="+std::to_string(alignment.lateral));
  } else if(std::abs(turn)>config_.yaw_tolerance) {
    start_local(0,0,Phase::Align,turn,LocalPurpose::Approach);return;
  }
  const size_t slot=t->fetched_quantity+1==t->planned_quantity?0:t->fetched_quantity==0?2:1;
  plan_pick(tcp,slot,true);
  enter(Phase::Grasp,"grasp");advance_fetch();
}
}  // namespace k1muse_manager
