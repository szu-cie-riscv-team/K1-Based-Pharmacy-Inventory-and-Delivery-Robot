#include "k1muse_manager/task_manager_node_impl.hpp"
#include <algorithm>

namespace k1muse_manager
{
int64_t TaskManagerNode::stamp(const std_msgs::msg::Header & h)
{
  return h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000u ? 0 :
    int64_t(h.stamp.sec) * 1000000000LL + h.stamp.nanosec;
}

const char * TaskManagerNode::phase_name(Phase p)
{
  switch (p) {
    case Phase::Prepare: return "prepare"; case Phase::ToShelf: return "to_shelf";
    case Phase::Lift: return "lift"; case Phase::Settle: return "settle";
    case Phase::Scan: return "scan"; case Phase::Detect: return "detect";
    case Phase::ArmAdjust: return "arm_adjust";
    case Phase::Align: return "align"; case Phase::Grasp: return "grasp";
    case Phase::Exit: return "exit"; case Phase::Recover: return "empty_recovery";
    case Phase::Withdraw: return "withdraw"; case Phase::Return: return "return";
    case Phase::NextTarget: return "next_target"; case Phase::TargetEntry: return "target_entry";
    case Phase::Finish: return "finish";
    case Phase::DeliveryNavigate: return "delivery_navigate";
    case Phase::DeliveryLocate: return "delivery_locate";
    case Phase::DeliveryAlign: return "delivery_align";
    case Phase::RestockPlatform: return "restock_platform";
    case Phase::RestockShelf: return "restock_shelf";
    case Phase::RestockAlign: return "restock_align";
    case Phase::RestockObserve: return "restock_observe";
    case Phase::RestockPick: return "restock_pick";
    case Phase::RestockOcrConfirm: return "restock_ocr_confirm";
    case Phase::RestockPlatformReset: return "restock_platform_reset";
    case Phase::RestockSelect: return "restock_select";
    case Phase::RestockApproach: return "restock_approach";
    case Phase::RestockInward: return "restock_inward";
    case Phase::RestockPlace: return "restock_place";
    case Phase::RestockWithdraw: return "restock_withdraw";
    case Phase::RestockConfirm: return "restock_confirm";
    case Phase::DeliveryUnload: return "delivery_unload";
    case Phase::DeliveryReady: return "delivery_ready";
    case Phase::DeliveryWithdraw: return "delivery_withdraw";
  }
  return "unknown";
}
bool TaskManagerNode::fresh(int64_t s, double age) const
{
  const double elapsed = (now().nanoseconds() - s)*1e-9;
  return s > 0 && elapsed >= 0 && elapsed <= age;
}
bool TaskManagerNode::hardware_ok(bool idle) const
{
  return arm_status_ && lift_status_ && fresh(stamp(arm_status_->header), config_.status_age) &&
    fresh(stamp(lift_status_->header), config_.status_age) && !arm_status_->has_fault &&
    arm_status_->diag_code!=ArmStatus::DIAG_HOME_REQUIRED &&
    !lift_status_->has_fault && lift_status_->is_homed &&
    std::isfinite(lift_status_->current_z) && (!idle || (!arm_status_->is_busy && !lift_status_->is_busy));
}
bool TaskManagerNode::stopped() const
{
  if(!odom_) {return false;}
  const auto & p=odom_->pose.pose.position; const auto & q=odom_->pose.pose.orientation;
  return odom_->header.frame_id=="odom" && odom_->child_frame_id=="base_link" &&
    std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(q.x) && std::isfinite(q.y) &&
    std::isfinite(q.z) && std::isfinite(q.w) && std::abs(q.x)<1e-3 && std::abs(q.y)<1e-3 &&
    std::abs(q.z*q.z+q.w*q.w-1)<1e-3 && fresh(stamp(odom_->header), config_.status_age) &&
    std::isfinite(odom_->twist.twist.linear.x) && std::isfinite(odom_->twist.twist.linear.y) &&
    std::isfinite(odom_->twist.twist.angular.z) &&
    std::hypot(odom_->twist.twist.linear.x, odom_->twist.twist.linear.y) < .02 &&
    std::abs(odom_->twist.twist.angular.z) < .05;
}
bool TaskManagerNode::chassis_idle(int64_t since) const
{
  // Firmware accepts an ARM combo action only in CTRL_CHS_STATE_IDLE; the odom
  // threshold above is not equivalent to that state.
  return chassis_status_ && fresh(stamp(chassis_status_->header), config_.status_age) &&
    stamp(chassis_status_->header) >= since && chassis_status_->state == 0U &&
    chassis_status_->motor_block_flags == 0U;
}
Json TaskManagerNode::feedback_state() const
{
  const auto current=now().nanoseconds();
  const auto age=[&](const auto & message) -> Json {
      return message ? Json((current-stamp(message->header))*1e-9) : Json(nullptr);
    };
  Json r={{"status_max_age_sec",config_.status_age},{"hardware_ok",hardware_ok()},{"stopped",stopped()},
    {"arm",nullptr},{"chassis",nullptr},{"lift",nullptr},{"odom",nullptr}};
  if(arm_status_) {r["arm"]={{"age_sec",age(arm_status_)},{"busy",bool(arm_status_->is_busy)},
    {"fault",bool(arm_status_->has_fault)},{"diag_code",arm_status_->diag_code},
    {"extended",arm_status_->extended},{"posture",arm_status_->posture},{"holding",arm_status_->holding},
    {"xyz",{arm_status_->current_x,arm_status_->current_y,arm_status_->current_z}}};}
  if(chassis_status_) {r["chassis"]={{"age_sec",age(chassis_status_)},
    {"state",int(chassis_status_->state)},{"motor_block_flags",int(chassis_status_->motor_block_flags)},
    {"wcs_vx",chassis_status_->wcs_vx},{"wcs_vy",chassis_status_->wcs_vy},
    {"omega",chassis_status_->omega}};}
  if(lift_status_) {r["lift"]={{"age_sec",age(lift_status_)},{"busy",bool(lift_status_->is_busy)},
    {"fault",bool(lift_status_->has_fault)},{"homed",bool(lift_status_->is_homed)},{"z_m",lift_status_->current_z}};}
  if(odom_) {const auto & v=odom_->twist.twist;const auto & q=odom_->pose.pose.orientation;
    r["odom"]={{"age_sec",age(odom_)},{"frame",odom_->header.frame_id},{"child_frame",odom_->child_frame_id},
      {"velocity",{v.linear.x,v.linear.y,v.angular.z}},{"quaternion",{q.x,q.y,q.z,q.w}}};}
  return r;
}
bool TaskManagerNode::matches(const std::shared_ptr<Active> & t, uint64_t operation) const
{
  return active_ == t && t->operation == operation;
}
void TaskManagerNode::event(const std::string & name, const std::string & detail)
{
  if (!active_ || !active_->business()) {return;}
  auto t = active_;
  if(t->is_survey()) {RCLCPP_INFO(get_logger(),"SURVEY id=%s event=%s %s",t->id.c_str(),name.c_str(),detail.c_str());survey_feedback();return;}
  RCLCPP_INFO(get_logger(), "TASK id=%s phase=%s step=%s op=%llu event=%s %s", t->id.c_str(),
    phase_name(t->phase), t->step_id.c_str(), static_cast<unsigned long long>(t->operation), name.c_str(), detail.c_str());
  if (t->fetch && t->fetch->is_active()) {
    auto feedback = std::make_shared<Fetch::Feedback>(); feedback->stage = std::string(phase_name(t->phase))+"/"+name;
    feedback->drug_name=t->drug;feedback->shelf_id=t->target.shelf_id;feedback->layer=t->target.layer;
    feedback->planned_quantity=t->planned_quantity;feedback->fetched_quantity=t->fetched_quantity;
    feedback->delivered_quantity=t->delivery_run?t->delivery_run->delivered:0;
    t->fetch->publish_feedback(feedback);
  }
}
void TaskManagerNode::enter(Phase phase, const std::string & step)
{
  update_budgets(); cancel_deadline(); auto t = active_; t->phase = phase; t->step_id = step;
  t->waiting_permit = false; t->candidates.clear();t->targets.reset(); t->step_started = Clock::now();
  event("enter");
}
void TaskManagerNode::cancel_deadline()
{
  stop_feedback_.reset();
  if (task_deadline_) {task_deadline_->cancel(); task_deadline_.reset();}
}
void TaskManagerNode::deadline(double seconds, const std::string & error)
{
  cancel_deadline(); auto t = active_; const auto op = t->operation;
  std::string reason=error;
  if(t->delivery_run && t->delivery_run->budget_active && t->error.empty() && !t->cancel && !t->pause_requested) {
    update_budgets();const double remaining=config_.framing.timeout-t->delivery_run->elapsed;
    if(remaining<seconds) {seconds=std::max(.001,remaining);reason="delivery alignment budget exhausted";}
  }
  task_deadline_ = create_wall_timer(std::chrono::duration<double>(seconds), [this,t,op,reason] {
    if (!matches(t,op)) {return;} cancel_deadline();
    if(t->restock && t->pending==Pending::None &&
      (t->phase==Phase::RestockPick || t->phase==Phase::RestockOcrConfirm)) {
      if(t->phase==Phase::RestockOcrConfirm) {restock_confirm_timeout();} else {restock_pick_timeout();}
      return;
    }
    fail(reason, t->pending != Pending::None);
  });
}
void TaskManagerNode::fail(const std::string & error, bool uncertain)
{
  if (!active_) {return;} auto t = active_;
  if (t->error.empty()) {t->error = error;}
  capture_failure();
  event("failed", "reason="+error);
  if(t->local_open) {zero_local();}
  if (t->nav_active) {t->cancel = true; cancel_nav(t); advance(); return;}
  if (t->pending == Pending::Local) {stop_local(); return;}
  if (t->pending == Pending::ArmReady) {
    cancel_deadline();t->pending=Pending::None;uncertain=false;
  }
  if (uncertain) {t->blocked = true; event("blocked"); return;}
  t->blocked = false; advance_business();
}
void TaskManagerNode::capture_failure()
{
  auto t=active_;if(!t || t->error.empty() || !t->failure_snapshot.is_null()) {return;}
  const auto & g=t->arm_goal;
  t->failure_snapshot={{"reason",t->error},{"phase",phase_name(t->phase)},{"step",t->step_id},
    {"operation",t->operation},{"stamp_ns",now().nanoseconds()},
    {"step_elapsed_ms",std::chrono::duration<double,std::milli>(Clock::now()-t->step_started).count()},
    {"vision",vision_diagnostics(*t)},{"hardware_result",t->hardware_diag},{"feedback",feedback_state()},
    {"navigation",navigation_diagnostics(*t)},
    {"last_arm_request",{{"command",g.command},{"xyz",{g.x,g.y,g.z}},{"roll",g.roll},{"pitch",g.pitch},{"target_rad",g.target_rad}}},
    {"last_lift_goal_m",t->lift_goal},{"target_stamp_ns",t->target_stamp},{"surface_arm_base",t->surface},
    {"search_offset_m",t->search_offset},{"framing_elapsed_sec",t->framing_elapsed}};
  event("failure_snapshot",t->failure_snapshot.dump());
}
void TaskManagerNode::web_call(const std::string & op, Json args, std::function<void()> done)
{
  auto t = active_; t->pending = Pending::Service; auto sequence = ++t->operation;
  args["manager_instance"] = instance_; args["context_id"] = t->context;
  args["business_id"] = t->id; args["sequence"] = ++gate_sequence_;
  auto req = std::make_shared<Control::Request>(); req->client_id = instance_;
  req->operation = op; req->request_id = std::to_string(gate_sequence_); req->arguments = args.dump();
  const bool opening = op == "set_business" && args.value("state",std::string()) == "starting";
  const bool wait_stop = op == "wait_stopped";
  if (!gate_->service_is_ready()) {
    t->pending=Pending::None;
    // A missing close/stop service cannot release an existing owner. Re-entering
    // finish_fetch/stop_local here would recursively retry the same unavailable RPC.
    fail("web motion owner unavailable", !opening); return;
  }
  deadline(config_.service_timeout, "web boundary acknowledgement timeout");
  try {gate_->async_send_request(req,[this,t,sequence,done=std::move(done),opening,wait_stop](
      rclcpp::Client<Control>::SharedFuture f) {
    if (!matches(t,sequence)) {return;}
    try {
      auto r=f.get();
      if (wait_stop && r->accepted && !operator_recovery_) {
        if (!task_deadline_) {return;}
        stop_feedback_=StopFeedback{Json::parse(r->result).at("odom_stamp_ns").get<int64_t>(),done};
        finish_stop_feedback();
        return;
      }
      cancel_deadline(); t->pending=Pending::None; t->blocked=false;
      if(operator_recovery_) {advance_operator_recovery();return;}
      if (!r->accepted) {fail("web boundary rejected: "+r->error,!opening); return;}
      done();
    } catch (const std::exception & e) {cancel_deadline();t->pending=Pending::None;fail(e.what(),true);}
  });} catch (const std::exception & e) {fail(e.what(),true);}
}
void TaskManagerNode::settle(Phase next)
{
  auto t=active_; enter(Phase::Settle,"wait_stopped"); t->next_phase=next;
  web_call("wait_stopped",Json::object(),[this,t] {
    if (!hardware_ok()) {fail("hardware not idle after positioning"); return;}
    const auto next=t->next_phase;enter(next,phase_name(next));t->barrier=now().nanoseconds();
    if(next==Phase::Detect && t->boundary_wait) {t->candidate={};}
    if(next==Phase::Align) {if(t->tracking_lost) {t->lost_since=Clock::now();}t->waiting_point=true;t->candidate={};t->candidates.clear();t->targets.reset();stage_boundary("after:framing_stop");}
    advance_business();
  });
}
bool TaskManagerNode::pause_boundary(const std::string & id)
{
  auto t=active_; t->step_id=id;
  if(t->skip_before==id) {t->skip_before.clear();}
  else if(!t->one_step && breakpoints_.count("before:"+id)) {t->pause_requested=true;}
  if(t->pause_requested) {cancel_deadline(); return true;} return false;
}
}  // namespace k1muse_manager
