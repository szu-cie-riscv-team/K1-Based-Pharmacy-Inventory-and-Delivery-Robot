#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace k1muse_manager
{
geometry_msgs::msg::Transform TaskManagerNode::restock_view() const
{
  const auto & r=*active_->restock;
  const auto & p=odom_->pose.pose.position;
  const auto & xy=*config_.geometry.camera_xy;
  const double yaw=yaw_of(odom_->pose.pose.orientation);
  const double x=p.x+std::cos(yaw)*xy[0]-std::sin(yaw)*xy[1]-r.ox;
  const double y=p.y+std::sin(yaw)*xy[0]+std::cos(yaw)*xy[1]-r.oy;
  const auto & q=*config_.geometry.camera_rotation;
  tf2::Matrix3x3 work(std::sin(r.yaw),-std::cos(r.yaw),0,
    std::cos(r.yaw),std::sin(r.yaw),0,0,0,1);
  tf2::Quaternion rotation;
  (work*tf2::Matrix3x3(tf2::Quaternion(0,0,std::sin(yaw/2),std::cos(yaw/2)))*
    tf2::Matrix3x3(tf2::Quaternion(q[0],q[1],q[2],q[3]))).getRotation(rotation);
  // The world-to-work basis uses right/inward/up, which is right handed.
  return tf2::toMsg(tf2::Transform(rotation, {std::sin(r.yaw)*x-std::cos(r.yaw)*y,
    std::cos(r.yaw)*x+std::sin(r.yaw)*y,r.camera_z+lift_status_->current_z-r.anchor_lift}));
}

void TaskManagerNode::restock_observe(const std::string & purpose)
{
  auto t=active_;auto & r=*t->restock;const auto & cfg=restock_config_;
  if(!stopped() || !hardware_ok()) {fail("restock observation requires stationary hardware");return;}
  const auto transform=restock_view();
  Json args={{"purpose",purpose},{"frame_id",r.frame},{"after_stamp_ns",now().nanoseconds()},
    {"work_from_optical",{{"translation_m",{transform.translation.x,transform.translation.y,transform.translation.z}},
      {"rotation_xyzw",{transform.rotation.x,transform.rotation.y,transform.rotation.z,transform.rotation.w}}}},
    {"cell_m",cfg.cell},{"evidence_margin_m",cfg.depth_margin}};
  double scan_step=0;
  if(purpose=="platform") {
    args["bounds_m"]={cfg.area[0],cfg.area[1],cfg.area[2],cfg.area[3],cfg.surface,cfg.surface};
    args["support_y_m"]={cfg.area[2],cfg.area[3]};
  } else {
    const auto & l=*r.layer;const auto & b=cfg.boxes.at(purpose=="shelf_confirm" ? r.drug : cargo_drugs_[r.slot]);
    const double lo=l.release_y-b.size[1]/2,hi=l.release_y+b.size[1]/2,z=l.target->height_m;
    if(purpose=="shelf_slot") {
      const double width=b.size[0]+2*cfg.placement_margin;
      args["bounds_m"]={l.band[0],l.band[1],std::min(0.0,lo-kFrontInsertM)-cfg.placement_margin,hi+cfg.placement_margin,z,
        z+b.size[2]+kFrontSetDownM+cfg.placement_margin};
      args["width_m"]=width;args["start_x_m"]=r.cursor;
      if(l.reference_y) {args["reference_y_m"]=*l.reference_y;}
      scan_step=width/2;
    } else {
      args["bounds_m"]={r.release_x-b.size[0]/2,r.release_x+b.size[0]/2,lo,hi,z,z+b.size[2]};
      args["support_y_m"]={lo,hi};
    }
  }
  auto req=std::make_shared<Control::Request>();req->operation="sample_restock";
  const auto op=++t->operation;req->request_id=t->id+":sample:"+std::to_string(op);req->arguments=args.dump();
  r.reserved_sample=true;
  deadline(config_.observation_timeout,"restock depth observation timeout");
  try {depth_control_->async_send_request(req,[this,t,op,purpose,transform,scan_step](rclcpp::Client<Control>::SharedFuture f){
    if(!matches(t,op)) {return;}
    auto & r=*t->restock;r.reserved_sample=false;cancel_deadline();
    if(t->cancel || !t->error.empty()) {advance_restock();return;}
    try {
      const auto reply=f.get();
      if(!reply->accepted) {fail(reply->error);return;}
      const auto result=Json::parse(reply->result);const auto state=result.at("state").get<std::string>();
      if(purpose=="platform") {
        r.remaining=state;r.drug.clear();r.confirm=RestockRun::Confirm{};
        enter(Phase::RestockPick,"restock_pick");
        advance_restock();return;
      }
      if(purpose=="shelf_confirm") {
        if(state!="confirmed") {fail("restock_released_unconfirmed");return;}
        const auto & layer=*r.layer->target;
        const auto key=layer.shelf_id+"/"+std::to_string(layer.layer);
        if(!r.placement_only) {r.inventory[key]=inventory_.apply_restock_inventory_delta(layer);}
        event("restock_confirmed","x_m="+std::to_string(r.release_x));
        ++r.shelved;r.released=nullptr;
        r.cursor=r.release_x+restock_config_.boxes.at(r.drug).size[0]/2+restock_config_.placement_margin;
        enter(Phase::RestockSelect,"restock_next");advance_restock();return;
      }
      event("restock_slot","state="+state+" camera_x_m="+std::to_string(transform.translation.x)+
        " start_x_m="+std::to_string(r.cursor)+" required_width_m="+std::to_string(2*scan_step)+
        (state=="usable"?" selected_x_m="+std::to_string(result.at("x_m").get<double>()):""));
      const auto & xy=*config_.geometry.camera_xy;
      const double stand=config_.observation_distance+xy[0];
      if(state=="usable") {
        r.search_unknown|=result.value("unknown_before_slot",true);
        r.release_x=result.at("x_m").get<double>();
        // Align the arm with the selected centre at the outer working distance.
        r.observe_x=r.ox+std::sin(r.yaw)*r.release_x-std::cos(r.yaw)*stand;
        r.observe_y=r.oy-std::cos(r.yaw)*r.release_x-std::sin(r.yaw)*stand;
        enter(Phase::RestockApproach,"restock_approach");advance_restock();return;
      }
      const double x=transform.translation.x;
      const double move=std::min(scan_step,r.layer->band[1]-x);
      if(state=="no_slot" || move<=config_.position_tolerance) {
        r.search_unknown|=state=="unknown";
        r.cursor=r.layer->band[1];enter(Phase::RestockSelect,"restock_alternate");advance_restock();return;
      }
      start_local(std::sin(r.yaw)*move,-std::cos(r.yaw)*move,Phase::RestockObserve,0,LocalPurpose::Qr);
    } catch(const std::exception & e) {fail(e.what());}
  });} catch(const std::exception & e) {r.reserved_sample=false;fail(e.what());}
}
}  // namespace k1muse_manager
