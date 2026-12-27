#include "k1muse_manager/task_manager_node_impl.hpp"

#include <algorithm>

namespace k1muse_manager
{
std::string TaskManagerNode::start_restock(const RestockLayer * placement)
{
  if(active_ || prepared_goal_ || recovery_pending_) {throw std::runtime_error("task_busy");}
  if(!restock_config_.error.empty()) {throw std::runtime_error(restock_config_.error);}
  if(!restock_config_.enabled) {throw std::runtime_error("restock_disabled");}
  const auto warehouse_error=warehouse_context_error();
  if(!warehouse_error.empty()) {throw std::runtime_error(warehouse_error);}
  const auto delivery_error=delivery_configuration_error();
  if(!delivery_error.empty()) {throw std::runtime_error(delivery_error);}
  if(!config_error_.empty()) {throw std::runtime_error(config_error_);}
  if(!config_.delivery.enabled || config_.grasp_mode!="front" || !profile().calibrated ||
    !config_.geometry.camera_xy || !config_.geometry.camera_rotation) {
    throw std::runtime_error("restock needs calibrated front grasp, camera and delivery platform");
  }
  const bool legacy_placement=!placement && restock_config_.placement_test;
  if(legacy_placement) {placement=restock_config_.placement_test;}
  const auto expected=legacy_placement?Holding::Unknown:Holding::Empty;
  if(motion_inhibited_ || !hardware_ready_for_task() || !stopped() || holding_!=expected ||
    ((!placement || legacy_placement) && (left_holding_!=expected || right_holding_!=expected))) {
    throw std::runtime_error("restock_transport_not_ready");
  }
  if(arm_status_->extended && arm_status_->holding!=ArmStatus::HOLDING_EMPTY) {
    throw std::runtime_error("restock_hand_not_empty");
  }
  if(!nav_->action_server_is_ready() || !gate_->service_is_ready() || !arm_client_->action_server_is_ready() ||
    !lift_client_->action_server_is_ready() || !yolo_->service_is_ready() ||
    !depth_control_->service_is_ready()) {
    throw std::runtime_error("restock_backend_unavailable");
  }
  auto t=std::make_shared<Active>();t->kind=TaskKind::Restock;t->restock=std::make_unique<RestockRun>();
  t->id=instance_+":restock:"+std::to_string(now().nanoseconds());t->context=context_;
  if(const auto * layer=placement) {
    t->restock->placement_only=true;
    t->restock->layer=layer;t->restock->slot=2;t->restock->remaining="empty";
    holding_=Holding::Empty;left_holding_=right_holding_=Holding::Confirmed;
    cargo_drugs_[2]=cargo_drugs_[1]=layer->target->drug;
    const auto & p=*layer->geometry->left_pose;
    t->pose.header.frame_id="map";t->pose.pose.position.x=p.x_m;t->pose.pose.position.y=p.y_m;
    t->pose.pose.orientation.z=std::sin(p.yaw_rad/2);t->pose.pose.orientation.w=std::cos(p.yaw_rad/2);
  } else {
    Task::Goal goal;goal.task_name=config_.delivery.point_name;t->delivery_pose=resolve(goal);
    goal.task_name=config_.return_point;t->return_pose=resolve(goal);
  }
  active_=t;inference_->business(true);advance();return t->id;
}

void TaskManagerNode::advance_restock()
{
  auto t=active_;auto & r=*t->restock;
  if(t->pending!=Pending::None || t->nav_active || t->blocked || !gate_state_.empty()) {return;}
  if(t->cancel || !t->error.empty()) {finish_restock();return;}
  if(t->delivery_run) {advance_delivery();return;}
  const auto go=[this,t](Phase phase){enter(phase,phase_name(phase));advance_restock();};
  const auto lift=[this,&go](double z,Phase phase) {
    if(std::abs(z-lift_status_->current_z)>.002) {send_lift(z,phase);} else {go(phase);}
  };
  const auto local=[this,&r](double x,double y,Phase next) {
    const auto & p=odom_->pose.pose.position;
    const double dx=x-p.x,dy=y-p.y,scale=std::min(1.,.5/std::max(.001,std::hypot(dx,dy)));
    start_local(dx*scale,dy*scale,next,warehouse_wrap(r.yaw-yaw_of(odom_->pose.pose.orientation)),LocalPurpose::Qr);
  };
  const auto at=[this,&r](double x,double y) {
    const auto & p=odom_->pose.pose.position;
    return std::hypot(x-p.x,y-p.y)<=config_.position_tolerance &&
      std::abs(warehouse_wrap(r.yaw-yaw_of(odom_->pose.pose.orientation)))<=config_.yaw_tolerance;
  };
  switch(t->phase) {
    case Phase::Prepare:
      if(!t->business_reserved) {
        web_call("set_business",{{"state","starting"}},[this,t]{t->business_reserved=true;advance_restock();});return;
      }
      if(!prepare_business_arm(true)) {return;}
      if(r.placement_only) {go(Phase::RestockShelf);return;}
      begin_navigation(t->delivery_pose,Phase::RestockPlatform);return;
    case Phase::RestockPlatform:
      ++r.batch;r.layer=nullptr;r.extra_view=false;r.remaining="unknown";r.frame.clear();
      t->align_attempts=0;
      r.tried.clear();r.targets.reset();t->pose=t->delivery_pose;
      lift(config_.delivery.search_height-*config_.geometry.lift_zero_height_m,Phase::RestockAlign);return;
    case Phase::RestockShelf:
      r.frame.clear();r.cursor=r.layer->band[0];
      lift(r.layer->observe_lift,Phase::RestockAlign);return;
    case Phase::RestockAlign: start_marker_alignment();return;
    case Phase::RestockObserve:
      if(r.reserved_sample) {return;}
      if(t->cv_maybe) {stop_cv([this]{advance_restock();});return;}
      if(!r.layer && !t->yolo_maybe) {
        if(!inference_->idle()) {
          if(!t->waiting_permit) {t->waiting_permit=true;deadline(config_.observation_timeout,"waiting for restock YOLO permit");}
          return;
        }
        t->waiting_permit=false;
        if(!targets_sub_) {targets_sub_=create_subscription<D3>("/k1muse/perception/arm_targets",rclcpp::QoS(1),
          [this](D3::ConstSharedPtr m){on_targets(m);});}
        toggle_yolo(true,[this,t]{t->barrier=now().nanoseconds();advance_restock();});return;
      }
      if(r.layer && t->depth_mode!="marker") {depth_mode("marker",[this]{advance_restock();});return;}
      restock_observe(r.layer?"shelf_slot":"platform");return;
    case Phase::RestockPick:
      if(!task_deadline_) {deadline(config_.observation_timeout,"restock target timeout");}
      restock_pick();return;
    case Phase::RestockOcrConfirm:
      if(r.confirm.pending) {return;}
      cancel_deadline();
      restock_plan_pick(r.confirm.tcp);return;
    case Phase::RestockPlatformReset: {
      const bool at_observation=at(r.observe_x,r.observe_y);
      if(at_observation && std::abs(r.anchor_lift-lift_status_->current_z)<=.002) {
        go(Phase::RestockObserve);return;
      }
      if(!prepare_business_arm(true)) {return;}
      if(!at_observation) {local(r.observe_x,r.observe_y,Phase::RestockPlatformReset);return;}
      lift(r.anchor_lift,Phase::RestockObserve);return;
    }
    case Phase::Grasp: advance_grasp();return;
    case Phase::RestockSelect: {
      const bool same=r.layer && holding_==Holding::Empty &&
        (cargo_drugs_[2]==r.layer->target->drug || cargo_drugs_[1]==r.layer->target->drug);
      if(same) {
        r.slot=cargo_drugs_[2]==r.layer->target->drug?2:1;
        if(r.cursor<r.layer->band[1]) {go(Phase::RestockObserve);return;}
      }
      if(t->cv_maybe || t->yolo_maybe || t->depth_mode!="off") {stop_vision([this]{advance_restock();});return;}
      const auto loaded=[this](std::size_t slot){return !cargo_drugs_[slot].empty();};
      if(!loaded(0) && !loaded(1) && !loaded(2)) {
        if(r.placement_only) {go(Phase::Finish);return;}
        if(r.remaining=="empty" || r.remaining=="no_target" || !r.unplaced.empty()) {go(Phase::Return);return;}
        if(!prepare_business_arm(true)) {return;}
        begin_navigation(t->delivery_pose,Phase::RestockPlatform);return;
      }
      if(r.placement_only) {fail("restock_no_slot: "+r.layer->target->drug);return;}
      const std::array<std::size_t,3> order{0,2,1};
      const auto slot=std::find_if(order.begin(),order.end(),[&](std::size_t i) {
        return loaded(i) && !r.unplaced.count(cargo_drugs_[i]);
      });
      const bool hand_blocks_trays=loaded(0) && r.unplaced.count(cargo_drugs_[0]);
      if(slot==order.end() || hand_blocks_trays) {
        if(!prepare_business_arm(true)) {return;}
        t->transport_prepared=false;
        begin_delivery(slot!=order.end());return;
      }
      if(!same) {
        r.slot=*slot;
        if(r.layer && r.layer->target->drug!=cargo_drugs_[r.slot]) {r.layer=nullptr;}
      }
      if(!r.layer) {r.search_unknown=false;}
      const auto & layers=restock_config_.layers;
      const auto start=r.layer?layers.begin()+(r.layer-layers.data())+1:layers.begin();
      const auto next=std::find_if(start,layers.end(),[&](const auto & l){return l.target->drug==cargo_drugs_[r.slot];});
      if(next==layers.end()) {
        const auto & drug=cargo_drugs_[r.slot];
        const auto state=r.search_unknown?"unconfirmed":"full";
        r.unplaced.emplace(drug,state);r.layer=nullptr;
        event("restock_no_slot","drug="+drug+" state="+state);
        advance_restock();return;
      }
      if(!prepare_business_arm(true)) {return;}
      r.layer=&*next;const auto & p=*r.layer->geometry->left_pose;
      Pose goal;goal.header.frame_id="map";goal.pose.position.x=p.x_m;goal.pose.position.y=p.y_m;
      goal.pose.orientation.z=std::sin(p.yaw_rad/2);goal.pose.orientation.w=std::cos(p.yaw_rad/2);
      begin_navigation(goal,Phase::RestockShelf);return;
    }
    case Phase::ArmAdjust: advance_arm_adjust();return;
    case Phase::RestockApproach: {
      if(!at(r.observe_x,r.observe_y)) {local(r.observe_x,r.observe_y,Phase::RestockApproach);return;}
      t->arm_retried=false;t->adjust={};
      event("restock_place_plan","distance_m="+std::to_string(r.layer->place_distance)+
        " lift_m="+std::to_string(r.layer->place_lift));
      go(Phase::RestockInward);return;
    }
    case Phase::RestockInward: {
      const auto & p=odom_->pose.pose.position;
      const double f=std::cos(r.yaw)*(p.x-r.ox)+std::sin(r.yaw)*(p.y-r.oy);
      const double target=-r.layer->place_distance;
      if(std::abs(target-f)>config_.position_tolerance) {
        local(r.observe_x+std::cos(r.yaw)*(target+config_.observation_distance+(*config_.geometry.camera_xy)[0]),
          r.observe_y+std::sin(r.yaw)*(target+config_.observation_distance+(*config_.geometry.camera_xy)[0]),Phase::RestockInward);return;
      }
      lift(r.layer->place_lift,Phase::RestockPlace);return;
    }
    case Phase::RestockPlace: {
      const auto & p=odom_->pose.pose.position;
      const auto point=restock_release_tcp(p.x,p.y,yaw_of(odom_->pose.pose.orientation),lift_status_->current_z);
      t->transport_prepared=false;
      send_placement("restock_place",r.slot,point,true);return;
    }
    case Phase::RestockWithdraw:
      if(!at(r.observe_x,r.observe_y)) {local(r.observe_x,r.observe_y,Phase::RestockWithdraw);return;}
      lift(r.layer->observe_lift,Phase::RestockConfirm);return;
    case Phase::RestockConfirm:
      if(!r.reserved_sample) {restock_observe("shelf_confirm");}return;
    case Phase::Return:
      if(t->cv_maybe || t->yolo_maybe || t->depth_mode!="off") {stop_vision([this]{advance_restock();});return;}
      if(!prepare_business_arm(true)) {return;}
      r.return_status="running";begin_navigation(t->return_pose,Phase::Finish);return;
    case Phase::Finish:
      if(!r.placement_only) {r.return_status="succeeded";}
      finish_restock();return;
    default:return;
  }
}

void TaskManagerNode::restock_arm_done()
{
  auto t=active_;auto & r=*t->restock;
  if(!t->hardware_result) {
    if(t->phase==Phase::Grasp && holding_==Holding::Empty) {cargo_drugs_[0].clear();}
    advance_restock();return;
  }
  t->hardware_result=false;
  if(t->phase==Phase::Grasp) {
    if(t->arm_goal.command==ArmGoal::GRIP) {cargo_drugs_[0]=r.drug;}
    if(++t->step_index<t->plan.pick.size()) {advance_restock();return;}
    if(r.slot!=0) {holding_=Holding::Empty;cargo_drugs_[0].clear();}
  }
  motion_inhibited_=false;
  t->barrier=now().nanoseconds();r.targets.reset();
  const std::array<Holding *,3> held{&holding_,&right_holding_,&left_holding_};
  if(t->phase==Phase::Grasp) {
    *held[r.slot]=Holding::Confirmed;cargo_drugs_[r.slot]=r.drug;++r.picked;
    t->align_attempts=0;
    r.tried.clear();r.drug.clear();
    enter(Phase::RestockPlatformReset,"restock_platform_reset");
  } else if(t->phase==Phase::RestockPlace) {
    r.drug=cargo_drugs_[r.slot];cargo_drugs_[r.slot].clear();*held[r.slot]=Holding::Empty;
    r.released={{"drug",r.drug},{"shelf_id",r.layer->target->shelf_id},{"layer",r.layer->target->layer},{"x_m",r.release_x}};
    enter(Phase::RestockWithdraw,"restock_withdraw");
  }
  restore_arm_position(t->phase);
  advance_restock();
}

Json TaskManagerNode::restock_status(const Active & t) const
{
  const auto & r=*t.restock;
  return {{"task_id",t.id},{"status",t.error.empty()?(t.cancel?"canceled":
      (r.return_status=="succeeded" || (r.placement_only && t.phase==Phase::Finish))?"succeeded":"running"):"failed"},
    {"phase",phase_name(t.phase)},{"batch",r.batch},{"platform_remaining",r.remaining},
    {"identification_source",restock_config_.drug_override.empty()?"yolo_map":"override"},
    {"drug_source",r.confirm.source.empty()?(restock_config_.drug_override.empty()?"yolo_map":"override"):r.confirm.source},
    {"ocr_confirmation",{{"enabled",enable_ocr_},{"diagnosis",r.confirm.diagnosis},
      {"target_id",r.confirm.target_id},{"expected_drug",r.confirm.expected_drug},
      {"confirmed_drug",r.confirm.drug.empty()?r.confirm.expected_drug:r.confirm.drug},
      {"source",r.confirm.source}}},
    {"picked_quantity",r.picked},{"shelved_quantity",r.shelved},
    {"returned_quantity",r.returned},{"unplaced_drugs",r.unplaced},
    {"return_status",r.return_status},{"reason",t.error},{"released_unconfirmed",r.released},{"inventory_update",r.inventory},
    {"inventory_persisted",inventory_.persisted()},
    {"target",r.layer?Json{{"shelf_id",r.layer->target->shelf_id},{"layer",r.layer->target->layer},{"drug",r.layer->target->drug}}:Json(nullptr)}};
}

void TaskManagerNode::finish_restock()
{
  auto t=active_;auto & r=*t->restock;
  if(t->local_open) {stop_local();return;}
  cancel_deadline();
  if(t->cv_maybe || t->yolo_maybe || t->depth_mode!="off") {stop_vision([this]{finish_restock();});return;}
  if(t->business_reserved && !t->resources_parked && ready_) {navigation_compute(t,false,true);return;}
  if(t->business_reserved) {
    web_call("set_business",{{"state","finished"},{"allow_motion",!motion_inhibited_}},[this,t]{
      t->business_reserved=false;finish_restock();
    });return;
  }
  if(r.return_status=="running") {r.return_status=t->cancel && t->error.empty()?"canceled":"failed";}
  auto result=restock_status(*t);
  end_ocr(t);
  last_result_={{"task_id",t->id},{"status",result.at("status")},{"message",t->error},{"restock",std::move(result)},{"ocr",std::move(t->ocr)}};
  active_.reset();inference_->business(false);
}
}  // namespace k1muse_manager
