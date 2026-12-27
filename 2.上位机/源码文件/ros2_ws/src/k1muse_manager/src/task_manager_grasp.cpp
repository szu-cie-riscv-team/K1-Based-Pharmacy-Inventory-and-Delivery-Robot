#include "k1muse_manager/task_manager_node_impl.hpp"

namespace k1muse_manager
{
const GraspProfile & TaskManagerNode::profile() const {return config_.grasp_mode=="top" ? config_.top : config_.front;}
const std::vector<ArmStep> & TaskManagerNode::steps() const
{
  return active_->phase==Phase::Recover ? active_->recovery : active_->phase==Phase::Exit ? active_->plan.exit : active_->plan.pick;
}
bool TaskManagerNode::prepare_business_arm(bool transport)
{
  auto t=active_;
  ArmGoal goal;
  if(arm_status_ && arm_status_->extended) {
    if(!hardware_ok() || !stopped()) {fail("Carry requires fresh idle hardware");return false;}
    if(ready_pose_ok()) {return true;}
    goal.command=ArmGoal::CARRY;
    goal.expected_lift_z_m=lift_status_->current_z;
  } else {
    if(transport ? t->transport_prepared : t->arm_prepared) {return true;}
    const auto & p=profile().poses.at(transport?"transport":"ready");
    goal.command=ArmGoal::MOVE_POSE;goal.x=p[0];goal.y=p[1];goal.z=p[2];goal.roll=p[3];goal.pitch=p[4];
  }
  t->posture=transport?Posture::Transport:Posture::Ready;
  t->step_id=transport?"transport_pose":"task_ready";t->step_started=Clock::now();
  send_arm({t->step_id,goal});
  advance();return false;
}
bool TaskManagerNode::return_standby(bool completed)
{
  auto t=active_;
  if(!completed || t->standby_done || holding_!=Holding::Empty ||
    left_holding_!=Holding::Empty || right_holding_!=Holding::Empty) {return true;}
  ArmGoal goal;goal.command=ArmGoal::HOME;t->posture=Posture::Standby;
  t->step_id="task_standby";t->step_started=Clock::now();send_arm({t->step_id,goal});
  if(t->error.empty() && t->business_reserved && !t->resources_parked && ready_) {
    navigation_compute(t,false,true);
  }
  return false;
}

void TaskManagerNode::plan_pick(const Point3 & tcp, size_t slot, bool front)
{
  // Slots are hand, right and left, while the firmware numbers left first.
  constexpr std::array<uint8_t,3> front_pick{
    ArmGoal::FRONT_PICK_HOLD,ArmGoal::FRONT_PICK_PLACE_RIGHT,ArmGoal::FRONT_PICK_PLACE_LEFT};
  constexpr std::array<uint8_t,3> top_pick{
    ArmGoal::TOP_PICK_HOLD,ArmGoal::TOP_PICK_PLACE_RIGHT,ArmGoal::TOP_PICK_PLACE_LEFT};
  ArmGoal goal;
  goal.command=(front?front_pick:top_pick)[slot];
  goal.x=tcp[0];goal.y=tcp[1];goal.z=tcp[2];
  goal.expected_lift_z_m=lift_status_->current_z;
  auto & t=*active_;
  t.plan={};t.plan.tcp=tcp;t.plan.pick={{front?"front_pick":"top_pick",goal}};
  t.step_index=0;
  if(local_timer_) {local_timer_->cancel();local_timer_.reset();}
}

void TaskManagerNode::append_tray_step(std::vector<ArmStep> & sequence, bool left)
{
  ArmGoal goal;
  goal.command=left?ArmGoal::PLACE_LEFT:ArmGoal::PLACE_RIGHT;
  sequence.push_back({"place_tray",goal});
}

void TaskManagerNode::send_grasp_step(ArmStep step)
{
  const auto cmd=step.goal.command;
  if((cmd>=ArmGoal::TOP_PICK_HOLD && cmd<=ArmGoal::PLACE_RIGHT) ||
    (cmd>=ArmGoal::FRONT_PICK_HOLD && cmd<=ArmGoal::FRONT_PICK_PLACE_RIGHT)) {
    step.goal.expected_lift_z_m=lift_status_->current_z;
  }
  active_->step_id=step.id;
  active_->step_started=Clock::now();
  send_arm(step);
}

void TaskManagerNode::advance_grasp()
{
  auto t=active_;
  if(t->step_index<steps().size()) {
    const auto & step=steps()[t->step_index];
    if(t->restock) {send_grasp_step(step);return;}
    if(pause_boundary(step.id)) {advance_fetch();return;}
    stop_vision([this,t,step] {
      if(t->cancel || !t->error.empty() || t->pause_requested) {advance_fetch();return;}
      send_grasp_step(step);
    });
  } else if(t->phase==Phase::Grasp) {
    if(holding_!=Holding::Confirmed) {fail("GRIP not confirmed");return;}
    stop_vision([this,t] {t->step_index=0;enter(Phase::Exit,"exit");advance_fetch();});
  } else if(t->phase==Phase::Recover) {
    motion_inhibited_=false;t->target_stamp=0;t->waiting_point=false;
    if(t->grip_attempts>1) {
      t->fetch_lines[t->fetch_index].result.reason="empty_grip";
      begin_fetch_return();
    } else {settle(t->framing_started ? Phase::Align : Phase::Detect);}
  } else {
    if(holding_!=Holding::Confirmed || motion_inhibited_) {fail("carry posture/holding not confirmed");return;}
    if(t->fetched_quantity+1>=t->planned_quantity) {complete_fetch_item();return;}
    append_tray_step(t->plan.exit,t->fetched_quantity==0);
    advance_fetch();
  }
}
}  // namespace k1muse_manager
