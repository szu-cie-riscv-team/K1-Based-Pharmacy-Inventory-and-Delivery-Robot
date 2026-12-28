#include "k1muse_manager/task_manager_node_impl.hpp"
#include <algorithm>
#include <limits>

namespace k1muse_manager
{
std::string TaskManagerNode::delivery_configuration_error() const
{
  const auto & d=config_.delivery;
  if(!d.error.empty()) {return d.error;}
  if(d.enabled && !points_.contains(d.point_name)) {return "delivery_point_unconfigured";}
  return "";
}

const char * TaskManagerNode::delivery_status(const Active & t) const
{
  if(!config_.delivery.enabled) {return "disabled";}
  if(t.delivery_run) {
    const auto & d=*t.delivery_run;
    if(d.delivered==d.sources.size()) {return "complete";}
    if(!t.error.empty()) {return "failed";}
    if(t.cancel) {return "canceled";}
    return t.phase==Phase::DeliveryNavigate && !t.nav_active ? "pending" : "running";
  }
  if(!t.error.empty()) {return "failed";}
  if(t.cancel) {return "canceled";}
  if(t.delivered_quantity && !t.onboard() && (t.phase==Phase::Return || t.phase==Phase::Finish)) {return "complete";}
  return !t.fetched_quantity && (t.phase==Phase::Return || t.phase==Phase::Finish) ? "skipped" : "pending";
}

void TaskManagerNode::start_delivery_task()
{
  if(active_ || prepared_goal_ || recovery_pending_) {throw std::runtime_error("task_busy");}
  const auto context=warehouse_context_error();
  if(!context.empty()) {throw std::runtime_error(context);}
  if(!config_.delivery.enabled) {throw std::runtime_error("delivery_disabled");}
  const auto error=delivery_configuration_error();
  if(!error.empty()) {throw std::runtime_error(error);}
  if(motion_inhibited_ || !hardware_ok() || !stopped() || !ready_pose_ok()) {
    throw std::runtime_error("delivery_transport_not_ready");
  }
  if(holding_==Holding::Unknown || left_holding_==Holding::Unknown || right_holding_==Holding::Unknown) {
    throw std::runtime_error("transport_unknown");
  }
  if(holding_==Holding::Empty && left_holding_==Holding::Empty && right_holding_==Holding::Empty) {
    throw std::runtime_error("transport_empty");
  }
  if(!nav_->action_server_is_ready() || !gate_->service_is_ready() ||
    !arm_client_->action_server_is_ready() || !lift_client_->action_server_is_ready()) {
    throw std::runtime_error("delivery_backend_unavailable");
  }
  auto t=std::make_shared<Active>();t->kind=TaskKind::Delivery;
  t->id=instance_+":delivery:"+std::to_string(now().nanoseconds());t->context=context_;
  Task::Goal goal;goal.task_name=config_.delivery.point_name;t->delivery_pose=resolve(goal);
  goal.task_name=config_.return_point;t->return_pose=resolve(goal);
  t->inventory_handled=true;
  active_=t;inference_->business(true);
  begin_delivery();
}

void TaskManagerNode::begin_delivery(bool hand_only)
{
  auto t=active_;
  t->arm_retried=false;t->adjust={};
  t->delivery_run=std::make_unique<DeliveryRun>();
  const Holding held[]={holding_,right_holding_,left_holding_};
  for(size_t i=0;i<(hand_only?1u:3u);++i) {if(held[i]==Holding::Confirmed) {t->delivery_run->sources.push_back(i);}}
  enter(t->kind==TaskKind::Delivery?Phase::Prepare:Phase::DeliveryNavigate,
    t->kind==TaskKind::Delivery?"delivery_prepare":"delivery_navigate");advance_delivery();
}

void TaskManagerNode::advance_delivery()
{
  if(operator_recovery_) {advance_operator_recovery();return;}
  auto t=active_;
  if(!t || wake_step_!=WakeStep::None || t->nav_active || t->blocked || t->pending!=Pending::None || t->upper_cancel_pending) {return;}
  update_budgets();auto & d=*t->delivery_run;
  if(t->cancel || !t->error.empty()) {
    if(t->restock) {finish_restock();} else {finish_fetch();}
    return;
  }
  if(d.budget_active && d.elapsed>=config_.framing.timeout) {fail("delivery alignment budget exhausted");return;}
  if(t->local_open) {stop_local();return;}
  if(t->pause_requested) {
    cancel_deadline();
    if(t->cv_maybe || t->depth_mode!="off") {stop_vision([this] {advance_delivery();});}
    return;
  }
  switch(t->phase) {
    case Phase::Prepare:
      web_call("set_business",{{"state","starting"}},[this,t] {
        t->business_reserved=true;enter(Phase::DeliveryNavigate,"delivery_navigate");advance_delivery();
      });break;
    case Phase::DeliveryNavigate:
      if(stage_boundary("before:delivery_navigate")) {return;}
      begin_navigation(t->delivery_pose,Phase::DeliveryLocate);break;
    case Phase::DeliveryLocate: case Phase::DeliveryAlign:
      start_marker_alignment();break;
    case Phase::ArmAdjust: advance_arm_adjust();break;
    case Phase::DeliveryUnload:
      if(d.index==d.sources.size()) {enter(Phase::DeliveryReady,"delivery_ready");advance_delivery();break;}
      {
        const size_t source=d.sources[d.index];
        const auto id=std::string("delivery_")+DeliveryRun::names[source];
        if(pause_boundary(id)) {advance_delivery();break;}
        send_placement(id,source,d.targets[source],false);
      }break;
    case Phase::DeliveryReady:
      {
        if(pause_boundary("delivery_ready")) {advance_delivery();break;}
        if(arm_status_->extended) {
          if(!prepare_business_arm(true)) {break;}
          const auto & p=odom_->pose.pose;
          d.withdraw_yaw=2*std::atan2(p.orientation.z,p.orientation.w);
          d.withdraw_x=p.position.x-config_.delivery.retreat_distance*std::cos(d.withdraw_yaw);
          d.withdraw_y=p.position.y-config_.delivery.retreat_distance*std::sin(d.withdraw_yaw);
          enter(Phase::DeliveryWithdraw,"delivery_withdraw");
          advance_delivery();break;
        }
        const auto & p=profile().poses.at("ready");
        ArmStep step;step.id="delivery_ready";step.goal.command=Arm::Goal::MOVE_POSE;
        step.goal.x=p[0];step.goal.y=p[1];step.goal.z=p[2];step.goal.roll=p[3];step.goal.pitch=p[4];
        t->step_started=Clock::now();send_arm(step);
      }break;
    case Phase::DeliveryWithdraw:
      {
        double dx=d.withdraw_x-odom_->pose.pose.position.x,dy=d.withdraw_y-odom_->pose.pose.position.y;
        const double distance=std::hypot(dx,dy);
        const auto & q=odom_->pose.pose.orientation;
        const double turn=warehouse_wrap(d.withdraw_yaw-2*std::atan2(q.z,q.w));
        if(config_.delivery.retreat_distance==0 ||
          (distance<=config_.position_tolerance && std::abs(turn)<=config_.yaw_tolerance)) {
          if(t->restock) {
            t->delivery_run.reset();
            enter(Phase::RestockSelect,"restock_platform_unloaded");advance_restock();break;
          }
          if(t->is_fetch && d.delivered==3) {
            const auto & line=t->fetch_lines[t->fetch_index].result;
            const auto next=t->fetch_index+(line.fetched_quantity==line.planned_quantity);
            if(next<t->fetch_lines.size()) {
              t->delivery_run.reset();
              t->search_ready=false;t->transport_prepared=false;t->arm_prepared=false;
              select_fetch_target(*t,next);
              enter(Phase::Prepare,"fetch_next_trip");advance_fetch();break;
            }
          }
          enter(Phase::Return,"return");advance_delivery();break;
        }
        if(distance>.5) {dx*=.5/distance;dy*=.5/distance;}
        start_local(dx,dy,Phase::DeliveryWithdraw,turn,LocalPurpose::Qr);
      }break;
    case Phase::Return: begin_navigation(t->return_pose,Phase::Finish);break;
    case Phase::Finish: finish_fetch();break;
    default: break;
  }
}

void TaskManagerNode::complete_delivery_item()
{
  auto t=active_;auto & d=*t->delivery_run;const auto source=d.sources[d.index];
  const auto & drug=cargo_drugs_[source];
  for(auto & line:t->fetch_lines) {
    if(line.result.drug_name==drug) {++line.result.delivered_quantity;break;}
  }
  cargo_drugs_[source].clear();
  if(source==1) {right_holding_=Holding::Empty;}
  if(source==2) {left_holding_=Holding::Empty;}
  holding_=Holding::Empty;++d.delivered;++t->delivered_quantity;
  if(t->restock) {++t->restock->returned;}
  event("delivery_item_complete",std::string("source=")+DeliveryRun::names[source]+" delivered="+std::to_string(d.delivered));
}
}  // namespace k1muse_manager
