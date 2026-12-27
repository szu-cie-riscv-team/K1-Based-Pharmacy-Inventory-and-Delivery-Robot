#include "k1muse_manager/task_manager_node_impl.hpp"
#include <algorithm>

namespace k1muse_manager
{
bool TaskManagerNode::select_fetch_target(Active & t,size_t index)
{
  const auto & next=t.fetch_lines[index].target;
  const bool reuse=t.search_ready && t.target.shelf_id==next.shelf_id;
  if(reuse) {
    // The shelf frame is frozen in odom before Nav2 is paused. Reuse it for
    // another layer instead of asking a paused AMCL for a fresh map transform.
    const auto & old=*t.target.observation_pose;const auto & goal=*next.observation_pose;
    const double a=std::atan2(t.inward_y,t.inward_x)-old.yaw_rad;
    const double dx=goal.x_m-old.x_m,dy=goal.y_m-old.y_m;
    const double odom_dx=std::cos(a)*dx-std::sin(a)*dy;
    const double odom_dy=std::sin(a)*dx+std::cos(a)*dy;
    t.shelf_odom_x+=odom_dx;t.shelf_odom_y+=odom_dy;
    t.initial_shelf_clearance-=odom_dx*t.inward_x+odom_dy*t.inward_y;
    t.approach_limit=std::clamp(t.initial_shelf_clearance-config_.approach.shelf_clearance,0.,config_.approach.max_travel);
  }
  t.fetch_index=index;t.target=next;t.drug=next.drug;t.expected_class=*next.fetch->class_id;
  const auto & p=*next.observation_pose;
  t.pose.header.frame_id="map";t.pose.pose.position.x=p.x_m;t.pose.pose.position.y=p.y_m;
  t.pose.pose.orientation.z=std::sin(p.yaw_rad/2);t.pose.pose.orientation.w=std::cos(p.yaw_rad/2);
  t.candidate={};t.last_candidate={};t.locked_id.clear();t.tracking_lost=false;
  t.coarse_lateral=false;t.probe_next_layer=false;t.rejected_fetch_tracks.clear();
  t.candidates.clear();t.targets.reset();t.target_stamp=0;t.waiting_point=false;
  t.frame_2d={};t.frame_3d={};t.candidate_summary={};t.last_point=nullptr;
  t.arm_retried=false;t.adjust={};
  t.align_attempts=0;t.approach_steps=0;t.grip_attempts=0;t.grip_succeeded=false;
  t.framing_started=false;t.framing_elapsed=0;t.scan_started=false;t.search_started=false;
  t.scan_elapsed=0;t.search_elapsed=0;t.reacquisitions=0;t.budget_tick=Clock::now();
  t.search_ready=reuse;t.left_confirmed=false;t.right_reached=false;t.boundary_wait=false;
  t.locating_right=false;t.left_marker={};t.right_marker={};t.cv_frame_stamp=0;t.qr_point_stamp=0;
  t.qr_moves=0;t.qr_travel=0;t.qr_context_error.clear();
  t.search_offset=0;t.search_start_offset=0;t.inward_offset=0;
  t.right_limit_m=*next.fetch->search_max_m;t.point_pair_status="not_attempted";
  if(!reuse) {t.initial_shelf_clearance=0;t.approach_limit=0;}
  t.camera_distance.reset();t.camera_lateral.reset();
  if(!reuse) {t.image_frame.clear();t.width=0;t.height=0;t.camera_from_arm.reset();}
  t.barrier=now().nanoseconds();t.step_index=0;t.inventory_handled=false;t.plan={};
  return reuse;
}

Json TaskManagerNode::fetch_items_state(const Active & t) const
{
  Json result=Json::array();
  for(const auto & line:t.fetch_lines) {
    const auto & r=line.result;
    result.push_back({{"drug_name",r.drug_name},{"shelf_id",line.target.shelf_id},{"layer",line.target.layer},
      {"requested_quantity",r.requested_quantity},{"planned_quantity",r.planned_quantity},
      {"fetched_quantity",r.fetched_quantity},{"delivered_quantity",r.delivered_quantity},{"reason",r.reason}});
  }
  return result;
}
}  // namespace k1muse_manager
