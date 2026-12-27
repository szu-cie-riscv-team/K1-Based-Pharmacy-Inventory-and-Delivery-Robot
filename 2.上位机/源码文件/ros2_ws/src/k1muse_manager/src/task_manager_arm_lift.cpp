#include "k1muse_manager/task_manager_node_impl.hpp"

namespace k1muse_manager
{

void TaskManagerNode::send_arm(const ArmStep & step)
{
  auto t=active_;
  if(!hardware_ok() || !stopped()) {fail("ARM precondition failed"); return;}
  if(arm_status_->extended && step.goal.command>=ArmGoal::FRONT_PLACE_FROM_HOLD &&
    step.goal.command<=ArmGoal::FRONT_PICK_PLACE_RIGHT) {
    const Point3 tcp=t->phase==Phase::Grasp?t->plan.tcp:Point3{step.goal.x,step.goal.y,step.goal.z};
    if(!carry_front_tcp_fits(tcp)) {
      if(t->adjust.count || t->arm_retried) {
        fail("front TCP outside working window after adjustment: "+Json(tcp).dump());
        return;
      }
      adjust_arm_position(step.goal.command,tcp,t->phase);return;
    }
  }
  const bool combo=step.goal.command>=ArmGoal::TOP_PICK_HOLD && step.goal.command<=ArmGoal::CARRY;
  if(combo && !chassis_idle(now().nanoseconds()-kArmChassisAgeNs)) {
    t->pending=Pending::ArmReady;
    deadline(config_.step_timeout,"ARM waiting for fresh chassis IDLE");
    stop_feedback_=StopFeedback{now().nanoseconds(),[this,step] {send_arm(step);}};
    return;
  }
  t->pending=Pending::Arm; t->arm_goal=step.goal;
  if(combo) {t->arm_goal.expected_lift_z_m=lift_status_->current_z;}
  t->sent_stamp=now().nanoseconds(); t->hardware_result=false;t->grip_succeeded=false;
  t->hardware_diag=nullptr;
  t->extended_arm=arm_status_->extended;
  t->expected_hand=arm_status_->holding;
  if(step.goal.command==ArmGoal::HOME || step.goal.command==ArmGoal::MOVE_POSE ||
    step.goal.command>=ArmGoal::TOP_PICK_HOLD) {motion_inhibited_=true;}
  const auto op=++t->operation; event("step_begin","command="+std::to_string(step.goal.command)+
    " xyz="+std::to_string(step.goal.x)+","+std::to_string(step.goal.y)+","+std::to_string(step.goal.z));
  deadline(config_.step_timeout,"ARM result/status timeout");
  rclcpp_action::Client<Arm>::SendGoalOptions opts;
  opts.goal_response_callback=[this,t,op](auto h) {
    if(matches(t,op) && !h) {t->pending=Pending::None; t->blocked=false; fail("ARM goal rejected");}
  };
  opts.result_callback=[this,t,op](const rclcpp_action::ClientGoalHandle<Arm>::WrappedResult & r) {
    if(!matches(t,op) || t->pending!=Pending::Arm) {return;}
    t->blocked=false; const auto v=r.result;
    t->hardware_diag={{"kind","arm"},{"step",t->step_id},{"operation",op},{"action",int(r.code)},
      {"result",v?Json(v->result):Json(nullptr)},{"reason",v?Json(v->reason):Json(nullptr)},
      {"fault",v?Json(v->fault_source):Json(nullptr)},{"diag_code",v?Json(v->diag_code):Json(nullptr)},
      {"tick_ms",v?Json(v->tick_ms):Json(nullptr)},{"exec_state",v?Json(v->exec_state):Json(nullptr)},
      {"events",v && v->events_valid?Json(v->events):Json(nullptr)},
      {"exec_valid",v && v->exec_valid},{"holding",v && v->exec_valid?Json(v->holding):Json(nullptr)},
      {"exec_step",v && v->exec_valid?Json(v->exec_step):Json(nullptr)}};
    event("arm_result","action="+std::to_string(int(r.code))+" result="+std::to_string(v?v->result:0)+
      " reason="+std::to_string(v?v->reason:0)+" fault="+std::to_string(v?v->fault_source:0));
    if(t->arm_goal.command==ArmGoal::GRIP && v && r.code==Code::SUCCEEDED && v->result==3 && v->reason==0 && v->fault_source==0) {t->grip_succeeded=true;}
    const bool empty_grip=t->arm_goal.command==ArmGoal::GRIP && v && r.code==Code::ABORTED &&
      v->result==5 && v->reason==9 && v->fault_source==0;
    if(empty_grip && !t->restock && !t->cancel && t->error.empty()) {
      ++t->grip_attempts;
      holding_=Holding::Empty; t->pending=Pending::ArmStatus; cancel_deadline();
      ArmGoal open; open.command=ArmGoal::GRIPPER; open.target_rad=profile().open_rad;
      ArmGoal back=t->arm_goal; back.command=ArmGoal::MOVE_POSE; back.x=t->plan.approach[0]; back.y=t->plan.approach[1]; back.z=t->plan.approach[2]; back.roll=profile().roll;back.pitch=profile().pitch;
      ArmGoal ready=back; const auto & p=profile().poses.at("ready"); ready.x=p[0];ready.y=p[1];ready.z=p[2];ready.roll=p[3];ready.pitch=p[4];
      t->recovery={{"empty_open",open},{"empty_retreat",back},{"empty_ready",ready}};
      t->step_index=0; enter(Phase::Recover,"empty_recovery"); deadline(config_.step_timeout,"empty grip idle status timeout");check_hardware(); return;
    }
    const auto cmd=t->arm_goal.command;
    const bool front_pick=cmd>=ArmGoal::FRONT_PICK_HOLD && cmd<=ArmGoal::FRONT_PICK_PLACE_RIGHT;
    const bool carry=cmd==ArmGoal::CARRY;
    const bool combo=cmd>=ArmGoal::TOP_PICK_HOLD && cmd<=ArmGoal::CARRY;
    const bool pick_hold=cmd==ArmGoal::TOP_PICK_HOLD || cmd==ArmGoal::FRONT_PICK_HOLD;
    if(r.code!=Code::SUCCEEDED || !v || v->result!=3 || v->reason || v->fault_source) {
      t->pending=Pending::ArmStatus;
      // PRECONDITION and execution failures do not authorize repositioning.
      const bool tcp_command=combo && !carry && cmd!=ArmGoal::PLACE_LEFT && cmd!=ArmGoal::PLACE_RIGHT;
      if(tcp_command && !t->arm_retried && !t->cancel && t->error.empty() &&
        r.code==Code::ABORTED && v && v->result==2 && !v->fault_source &&
        (v->reason==6 || v->reason==7 || v->reason==15 || (front_pick && v->reason==5))) {
        t->arm_terminal_tick=v->tick_ms;
        t->adjust.resume=t->phase;t->phase=Phase::ArmAdjust;t->arm_retried=true;
        check_hardware();return;
      }
      if(combo && (!v || v->result!=2)) {
        const bool known=v && v->exec_valid;
        const bool events=known && v->events_valid && (v->exec_state==3 || v->exec_state==4);
        holding_=known && v->holding==2?Holding::Confirmed:
          known && (v->holding==1 || v->holding==3)?Holding::Empty:Holding::Unknown;
        if(!events || (v->events & 4)) {
          if(cmd==ArmGoal::TOP_PICK_PLACE_LEFT || cmd==ArmGoal::FRONT_PICK_PLACE_LEFT ||
            cmd==ArmGoal::PLACE_LEFT) {left_holding_=Holding::Unknown;}
          if(cmd==ArmGoal::TOP_PICK_PLACE_RIGHT || cmd==ArmGoal::FRONT_PICK_PLACE_RIGHT ||
            cmd==ArmGoal::PLACE_RIGHT) {right_holding_=Holding::Unknown;}
        }
        if(!events || (v->events & 1)) {
          if(cmd==ArmGoal::TOP_PLACE_FROM_LEFT || cmd==ArmGoal::FRONT_PLACE_FROM_LEFT) {left_holding_=Holding::Unknown;}
          if(cmd==ArmGoal::TOP_PLACE_FROM_RIGHT || cmd==ArmGoal::FRONT_PLACE_FROM_RIGHT) {right_holding_=Holding::Unknown;}
        }
      }
      if(cmd==ArmGoal::GRIP && holding_!=Holding::Confirmed) {holding_=empty_grip ? Holding::Empty : Holding::Unknown;}
      if(t->error.empty()) {t->error="ARM terminal failure step="+t->step_id+" details="+t->hardware_diag.dump();}
      capture_failure();
      check_hardware();return;
    }
    t->arm_terminal_tick=v->tick_ms;
    if(combo && !carry) {
      t->expected_hand=pick_hold?ArmStatus::HOLDING_CONFIRMED:ArmStatus::HOLDING_EMPTY;
    }
    t->pending=Pending::ArmStatus;t->hardware_result=true;
    check_hardware();
  };
  try {arm_client_->async_send_goal(t->arm_goal,opts);} catch(const std::exception & e) {fail(e.what(),true);}
}
void TaskManagerNode::send_lift(double target, Phase next)
{
  auto t=active_;
  const float wire_target=static_cast<float>(target);
  if(!hardware_ok() || !stopped() || motion_inhibited_ || !std::isfinite(wire_target) || wire_target<static_cast<float>(kLiftMinM) || wire_target>static_cast<float>(kLiftMaxM)) {fail("LIFT precondition/range failed");return;}
  t->pending=Pending::Lift; t->lift_goal=target; t->next_phase=next; t->sent_stamp=now().nanoseconds(); t->hardware_result=false;
  t->hardware_diag=nullptr;
  const auto op=++t->operation; Lift::Goal goal; goal.command=Lift::Goal::MOVE_Z;goal.target_z_m=target;
  deadline(config_.step_timeout,"LIFT result/status timeout"); event("lift_begin","z="+std::to_string(target));
  rclcpp_action::Client<Lift>::SendGoalOptions opts;
  opts.goal_response_callback=[this,t,op](auto h) {if(matches(t,op) && !h) {t->pending=Pending::None; t->blocked=false;fail("LIFT goal rejected");}};
  opts.result_callback=[this,t,op](const rclcpp_action::ClientGoalHandle<Lift>::WrappedResult & r) {
    if(!matches(t,op)) {return;} t->blocked=false;
    t->hardware_diag={{"kind","lift"},{"step",t->step_id},{"operation",op},{"action",int(r.code)},
      {"result",r.result?Json(r.result->result):Json(nullptr)},
      {"reject",r.result?Json(r.result->reject_reason):Json(nullptr)},{"fault",r.result?Json(r.result->fault_reason):Json(nullptr)}};
    event("lift_result","action="+std::to_string(int(r.code))+" result="+std::to_string(r.result?r.result->result:0)+
      " reject="+std::to_string(r.result?r.result->reject_reason:0)+" fault="+std::to_string(r.result?r.result->fault_reason:0));
    if(r.code!=Code::SUCCEEDED || !r.result || r.result->result!=3 || r.result->reject_reason || r.result->fault_reason) {
      t->pending=Pending::LiftStatus; if(t->error.empty()) {t->error="LIFT terminal failure details="+t->hardware_diag.dump();}
      capture_failure();check_hardware(); return;
    }
    t->pending=Pending::LiftStatus; t->hardware_result=true; check_hardware();
  };
  try {lift_client_->async_send_goal(goal,opts);} catch(const std::exception & e) {fail(e.what(),true);}
}
void TaskManagerNode::check_hardware()
{
  if(operator_recovery_) {advance_operator_recovery();return;}
  auto t=active_; if(!t || !t->business()) {return;}
  if((t->pending!=Pending::ArmStatus && t->pending!=Pending::LiftStatus) || !hardware_ok() || !stopped()) {return;}
  if(t->pending==Pending::LiftStatus) {
    if(stamp(lift_status_->header)<t->sent_stamp) {return;}
  } else {
    if(stamp(arm_status_->header)<t->sent_stamp) {return;}
    if(t->extended_arm && (t->hardware_result || (t->phase==Phase::ArmAdjust && t->error.empty()))) {
      if(!arm_status_->extended || !arm_tick_after(arm_status_->tick_ms,t->arm_terminal_tick) ||
        arm_status_->active_source) {return;}
      const auto cmd=t->arm_goal.command;
      if(t->hardware_result && cmd>=ArmGoal::TOP_PICK_HOLD &&
        (arm_status_->posture!=ArmStatus::POSTURE_CARRY || arm_status_->holding!=t->expected_hand)) {
        return;
      }
      if(t->hardware_result && cmd==ArmGoal::HOME && arm_status_->holding!=ArmStatus::HOLDING_EMPTY) {return;}
    }
  }
  t->blocked=false; hardware_done();
}
void TaskManagerNode::hardware_done()
{
  auto t=active_; const bool lift=t->pending==Pending::LiftStatus;
  cancel_deadline(); t->pending=Pending::None;
  event("step_end","elapsed_ms="+std::to_string(std::chrono::duration<double,std::milli>(Clock::now()-t->step_started).count()));
  if(t->posture!=Posture::None) {
    if(t->hardware_result) {
      motion_inhibited_=false;
      if(t->posture==Posture::Ready) {t->arm_prepared=true;}
      else if(t->posture==Posture::Transport) {t->transport_prepared=true;}
      else {t->standby_done=true;}
    }
    t->posture=Posture::None;t->hardware_result=false;advance();return;
  }
  if(!lift && t->phase==Phase::ArmAdjust) {
    if(t->cancel || !t->error.empty()) {advance_business();return;}
    const auto & g=t->arm_goal;
    const auto resume=t->adjust.resume;
    adjust_arm_position(g.command,resume==Phase::Grasp?t->plan.tcp:Point3{g.x,g.y,g.z},resume);
    return;
  }
  if(!lift && t->hardware_result && t->grip_succeeded && t->arm_goal.command==ArmGoal::GRIP) {holding_=Holding::Confirmed;}
  if(t->restock && !t->delivery_run) {
    if(lift && !t->cancel && t->error.empty()) {settle(t->next_phase);}
    else if(lift) {advance_restock();}
    else {restock_arm_done();}
    return;
  }
  if(t->delivery_run) {
    if(lift) {
      if(t->cancel || !t->error.empty()) {advance_delivery();return;}
      settle(t->next_phase);return;
    }
    if(t->hardware_result) {
      motion_inhibited_=false;
      if(t->phase==Phase::DeliveryUnload) {
        complete_delivery_item();
        ++t->delivery_run->index;t->arm_retried=false;
      }
      if(t->one_step || breakpoints_.count("after:"+t->step_id)) {t->one_step=false;t->pause_requested=true;}
      if(t->phase==Phase::DeliveryUnload) {restore_arm_position(Phase::DeliveryUnload);}
      if(t->phase==Phase::DeliveryReady) {
        auto & d=*t->delivery_run;const auto & p=odom_->pose.pose;
        d.withdraw_yaw=2*std::atan2(p.orientation.z,p.orientation.w);
        d.withdraw_x=p.position.x-config_.delivery.retreat_distance*std::cos(d.withdraw_yaw);
        d.withdraw_y=p.position.y-config_.delivery.retreat_distance*std::sin(d.withdraw_yaw);
        enter(Phase::DeliveryWithdraw,"delivery_withdraw");
      }
    }
    t->hardware_result=false;advance_delivery();return;
  }
  const auto cmd=t->arm_goal.command;
  if(!lift && t->hardware_result &&
    ((cmd>=ArmGoal::TOP_PICK_HOLD && cmd<=ArmGoal::PLACE_RIGHT) ||
    (cmd>=ArmGoal::FRONT_PICK_HOLD && cmd<=ArmGoal::FRONT_PICK_PLACE_RIGHT))) {
    t->hardware_result=false;motion_inhibited_=false;complete_fetch_item();return;
  }
  if(lift && t->is_survey()) {if(t->cancel || !t->error.empty()) {advance_survey();return;}settle_survey(t->survey_run->next);return;}
  if(lift) {if(t->cancel || !t->error.empty()) {advance_fetch();return;} settle(t->next_phase);return;}
  if(t->hardware_result && t->arm_goal.command==ArmGoal::MOVE_POSE &&
    ([&] {
      for(const auto * name:{"ready","carry"}) {
        const auto found=profile().poses.find(name);if(found==profile().poses.end()) {continue;}
        const auto & p=found->second;const auto & g=t->arm_goal;
        if(std::abs(g.roll-p[3])<1e-3 && std::abs(g.pitch-p[4])<1e-3 &&
          std::abs(g.x-p[0])<1e-4 && std::abs(g.y-p[1])<1e-4 && std::abs(g.z-p[2])<1e-4) {return true;}
      }return false;
    })()) {motion_inhibited_=false;}
  if(!(t->phase==Phase::Recover && t->arm_goal.command==ArmGoal::GRIP)) {++t->step_index;}
  if(t->one_step || breakpoints_.count("after:"+t->step_id)) {t->one_step=false;t->pause_requested=true;}
  if(t->hardware_result && t->phase==Phase::Exit && t->target.fetch->grasp=="front" &&
    t->step_index>=steps().size() && t->fetched_quantity+1>=t->planned_quantity &&
    holding_==Holding::Confirmed && !motion_inhibited_) {
    complete_fetch_item();return;
  }
  advance_fetch();
}
}  // namespace k1muse_manager
