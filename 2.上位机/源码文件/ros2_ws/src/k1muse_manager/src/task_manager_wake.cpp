#include "k1muse_manager/task_manager_node_impl.hpp"

namespace k1muse_manager
{
bool TaskManagerNode::hardware_ready_for_task() const
{
  // Only our own short gripper sequence may overlap task admission. Physical
  // execution still waits for its terminal result and fresh idle feedback.
  if(wake_step_==WakeStep::None) {return hardware_ok();}
  return hardware_ok(false) && !lift_status_->is_busy;
}

void TaskManagerNode::start_gripper_feedback()
{
  if(!config_.wake_feedback.enabled || wake_step_!=WakeStep::None || active_ || !ready_ ||
    recovery_pending_ || motion_inhibited_ || holding_!=Holding::Empty ||
    left_holding_!=Holding::Empty || right_holding_!=Holding::Empty ||
    !hardware_ok() || !stopped() ||
    (arm_status_->extended && arm_status_->holding!=ArmStatus::HOLDING_EMPTY) ||
    !arm_client_ || !arm_client_->action_server_is_ready()) {return;}
  wake_error_.clear();
  send_gripper_feedback(true);
}

void TaskManagerNode::send_gripper_feedback(bool opening)
{
  const auto sequence=++wake_sequence_;
  wake_step_=opening?WakeStep::Open:WakeStep::Close;
  wake_result_=false;wake_success_=false;wake_sent_=now().nanoseconds();
  if(wake_deadline_) {wake_deadline_->cancel();}
  wake_deadline_=create_wall_timer(std::chrono::duration<double>(config_.step_timeout),[this,sequence] {
    if(sequence!=wake_sequence_) {return;}
    wake_deadline_->cancel();
    wake_error_="gripper feedback terminal/idle unresolved";
    RCLCPP_ERROR(get_logger(),"WAKE %s; no replay, hardware ownership retained",wake_error_.c_str());
  });
  Arm::Goal goal;goal.command=Arm::Goal::GRIPPER;
  goal.target_rad=opening?config_.wake_feedback.open_rad:0.0;
  RCLCPP_INFO(get_logger(),"WAKE gripper=%s target_rad=%.3f",opening?"open":"close",goal.target_rad);
  rclcpp_action::Client<Arm>::SendGoalOptions options;
  options.goal_response_callback=[this,sequence](auto handle) {
    if(sequence!=wake_sequence_) {return;}
    if(!handle) {
      wake_result_=true;wake_error_="gripper feedback goal rejected";
      RCLCPP_WARN(get_logger(),"WAKE %s",wake_error_.c_str());check_gripper_feedback();
    }
  };
  options.result_callback=[this,sequence](const rclcpp_action::ClientGoalHandle<Arm>::WrappedResult & reply) {
    if(sequence!=wake_sequence_) {return;}
    const auto & result=reply.result;
    if(!result || !result->result) {
      wake_error_="gripper feedback hardware completion unknown";
      RCLCPP_ERROR(get_logger(),"WAKE %s",wake_error_.c_str());return;
    }
    wake_result_=true;
    wake_success_=reply.code==Code::SUCCEEDED && result->result==3 &&
      !result->reason && !result->fault_source;
    if(!wake_success_) {
      wake_error_="gripper feedback terminal failure";
      RCLCPP_WARN(get_logger(),"WAKE %s result=%u reason=%u diag=%u",
        wake_error_.c_str(),result->result,result->reason,result->diag_code);
    }
    check_gripper_feedback();
  };
  try {arm_client_->async_send_goal(goal,options);}
  catch(const std::exception & error) {
    wake_error_=error.what();
    RCLCPP_ERROR(get_logger(),"WAKE send unresolved: %s",wake_error_.c_str());
  }
}

void TaskManagerNode::check_gripper_feedback()
{
  if(operator_recovery_) {return;}
  if(wake_step_==WakeStep::None || !wake_result_ || !hardware_ok() || !stopped()) {return;}
  const auto & stamp=arm_status_->header.stamp;
  if(int64_t(stamp.sec)*1000000000LL+stamp.nanosec<wake_sent_) {return;}
  if(wake_step_==WakeStep::Open && wake_success_) {send_gripper_feedback(false);return;}
  wake_deadline_->cancel();wake_deadline_.reset();wake_step_=WakeStep::None;
  RCLCPP_INFO(get_logger(),"WAKE gripper finished success=%d",wake_success_);
  if(active_) {advance();}
}
}  // namespace k1muse_manager
