#include "k1muse_manager/task_manager_node_impl.hpp"
#include <utility>

namespace k1muse_manager
{
void TaskManagerNode::start_operator_recovery(bool lower,const std::string & request)
{
  if(request.empty()) {throw std::runtime_error("missing recovery request ID");}
  if(operator_recovery_result_.value("request_id","")==request) {return;}
  if(operator_recovery_) {throw std::runtime_error("operator_recovery_busy");}
  if(!arm_stop_client_ || !arm_stop_client_->service_is_ready()) {
    throw std::runtime_error("ARM STOP service unavailable; update communication");
  }
  if(lower && !arm_client_->action_server_is_ready()) {throw std::runtime_error("ARM Action unavailable");}
  operator_recovery_=std::make_unique<OperatorRecovery>();
  auto & r=*operator_recovery_;r.lower=lower;
  r.depth_required=active_ && active_->depth_mode!="off";
  r.end=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(config_.step_timeout));
  operator_recovery_result_={{"status","running"},{"request_id",request},{"operation",lower?"recover_lower":"recover_upper"}};
  r.was_inhibited=motion_inhibited_;
  recovery_pending_=true;motion_inhibited_=true;++recovery_sequence_;cancel_deadline();
  if(active_) {active_->cancel=true;active_->pause_requested=false;active_->upper_cancel_pending=false;}
  if(local_timer_) {local_timer_->cancel();local_timer_.reset();}zero_local();
  if(qr_request_pub_) {qr_request_pub_->publish(D2{});}
  if(wake_deadline_) {wake_deadline_->cancel();wake_deadline_.reset();}
  ++wake_sequence_;wake_step_=WakeStep::None;
  inference_->business(true);
  operator_recovery_timer_=create_wall_timer(std::chrono::milliseconds(100),[this] {advance_operator_recovery();});
  advance_operator_recovery();
}

void TaskManagerNode::advance_operator_recovery()
{
  if(!operator_recovery_) {return;}
  auto & r=*operator_recovery_;
  if(Clock::now()>=r.end) {finish_operator_recovery("recovery timeout; original state/result unresolved");return;}
  if(active_) {active_->cancel=true;active_->pause_requested=false;}
  const bool nav_inflight=active_ && (!active_->business() || active_->nav_active) && active_->sent && !active_->terminal;
  if(nav_inflight && active_->nav) {cancel_nav(active_);}
  if(r.waiting) {return;}
  const auto serial=recovery_sequence_;
  const auto current=[this,serial] {return operator_recovery_ && serial==recovery_sequence_;};
  operator_recovery_result_["step"]=r.step;
  try {
    if(r.step==0) {
      r.waiting=true;r.sent=now().nanoseconds();
      arm_stop_client_->async_send_request(std::make_shared<Trigger::Request>(),[this,current](rclcpp::Client<Trigger>::SharedFuture f) {
        if(!current()) {return;}const auto reply=f.get();
        if(!reply->success) {finish_operator_recovery(reply->message);return;}
        operator_recovery_->waiting=false;operator_recovery_->step=1;
        advance_operator_recovery();
      });return;
    }
    if(r.step==1) {
      if(!gate_state_.empty() || prepared_goal_ || nav_inflight) {return;}
      if(active_ && (active_->pending==Pending::Service || active_->pending==Pending::Lift)) {return;}
      if(!arm_status_ || !lift_status_ || !fresh(stamp(arm_status_->header),config_.status_age) ||
        !fresh(stamp(lift_status_->header),config_.status_age) || stamp(arm_status_->header)<r.sent || stamp(lift_status_->header)<r.sent ||
        arm_status_->is_busy || lift_status_->is_busy || !stopped()) {return;}
      // STOP/terminal plus idle feedback settles the old owner before it is retired.
      auto old=std::exchange(active_,{});
      if(old) {
        ++old->operation;
        if(old->fetch && old->fetch->is_active()) {
          auto result=std::make_shared<Fetch::Result>();result->message="Operator recovery";
          result->requested_quantity=old->requested_quantity;result->planned_quantity=old->planned_quantity;
          result->fetched_quantity=old->fetched_quantity;
          result->delivered_quantity=old->delivery_run?old->delivery_run->delivered:0;
          for(const auto & line:old->fetch_lines) {result->items.push_back(line.result);}
          old->fetch->abort(result);
        }
        if(old->survey && old->survey->is_active()) {auto result=std::make_shared<Survey::Result>();result->message="Operator recovery";old->survey->abort(result);}
        if(old->handle && old->handle->is_active()) {auto result=std::make_shared<Task::Result>();result->message="Operator recovery";old->handle->abort(result);}
        last_result_["operator_recovery"]=operator_recovery_result_["request_id"];
      }
      wake_step_=WakeStep::None;wake_error_.clear();wake_result_=wake_success_=false;
      cv_sub_.reset();qr_point_sub_.reset();detections_sub_.reset();targets_sub_.reset();
      camera_info_sub_.reset();tf_listener_.reset();tf_buffer_.reset();
      r.step=r.lower?2:4;
    }
    if(r.step==2) {
      ArmGoal home;home.command=ArmGoal::HOME;
      r.waiting=true;r.sent=now().nanoseconds();
      r.end=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(config_.step_timeout));
      rclcpp_action::Client<Arm>::SendGoalOptions options;
      options.goal_response_callback=[this,current](auto handle) {
        if(current() && !handle) {finish_operator_recovery("recovery ARM goal rejected");}
      };
      options.result_callback=[this,current](const rclcpp_action::ClientGoalHandle<Arm>::WrappedResult & result) {
        if(!current()) {return;}
        const auto reply=result.result;
        operator_recovery_result_["arm_result"]={{"result",reply?int(reply->result):-1},
          {"reason",reply?int(reply->reason):-1},{"diag_code",reply?int(reply->diag_code):-1}};
        if(result.code!=Code::SUCCEEDED || !reply || reply->result!=3 || reply->reason || reply->fault_source) {
          finish_operator_recovery("recovery ARM terminal failure");return;
        }
        auto & recovery=*operator_recovery_;
        recovery.terminal_tick=reply->tick_ms;recovery.waiting=false;recovery.step=3;
        advance_operator_recovery();
      };
      arm_client_->async_send_goal(home,options);return;
    }
    if(r.step==3) {
      if(!hardware_ok() || !stopped() || stamp(arm_status_->header)<r.sent) {return;}
      if(arm_status_->extended && (!arm_tick_after(arm_status_->tick_ms,r.terminal_tick) ||
        arm_status_->active_source || arm_status_->holding!=ArmStatus::HOLDING_EMPTY)) {return;}
      r.step=4;
    }
    if(r.step==4) {
      // Quiesce the actual depth provider; perception configuration/TF is retained.
      r.waiting=true;
      auto request=std::make_shared<Control::Request>();request->client_id="task_manager";
      request->request_id="recovery_depth_"+std::to_string(serial);request->operation="set_mode";
      request->arguments="{\"mode\":\"off\"}";
      if(!depth_control_ || !depth_control_->service_is_ready()) {
        if(r.depth_required) {finish_operator_recovery("depth stop provider unavailable");return;}
        r.waiting=false;r.step=5;
      }
      else {
        depth_control_->async_send_request(request,[this,current](rclcpp::Client<Control>::SharedFuture f) {
          if(!current()) {return;}if(!f.get()->accepted) {finish_operator_recovery("depth stop rejected");return;}
          operator_recovery_->waiting=false;operator_recovery_->step=5;advance_operator_recovery();
        });return;
      }
    }
    if(r.step==5 || r.step==6) {
      if(r.step==6 && !ready_) {r.step=7;}
      else {
        if(!gate_->service_is_ready()) {finish_operator_recovery("web motion owner unavailable");return;}
        auto request=std::make_shared<Control::Request>();request->client_id=instance_;
        request->request_id="recovery_web_"+std::to_string(serial)+"_"+std::to_string(r.step);
        request->operation=r.step==5?"operator_recovery":"set_navigation_compute";
        request->arguments=Json{{"manager_instance",instance_},{"context_id",context_},
          {"business_id",""},{"state","parked"}}.dump();
        r.waiting=true;
        gate_->async_send_request(request,[this,current](rclcpp::Client<Control>::SharedFuture f) {
          if(!current()) {return;}const auto reply=f.get();
          if(!reply->accepted) {finish_operator_recovery(reply->error);return;}
          auto & recovery=*operator_recovery_;recovery.waiting=false;++recovery.step;
          advance_operator_recovery();
        });return;
      }
    }
    if(r.step==7) {
      r.waiting=true;
      inference_->recover([this,current](bool ok) {
        if(!current()) {return;}if(!ok) {finish_operator_recovery("inference recovery failed");return;}
        auto & recovery=*operator_recovery_;recovery.waiting=false;recovery.step=8;
        inference_->business(false);advance_operator_recovery();
      });return;
    }
    if(r.step==8 && inference_->idle()) {finish_operator_recovery();}
  } catch(const std::exception & error) {finish_operator_recovery(error.what());}
}

void TaskManagerNode::finish_operator_recovery(const std::string & error)
{
  const bool lower=operator_recovery_->lower;
  operator_recovery_timer_->cancel();operator_recovery_timer_.reset();
  if(!error.empty()) {inference_->abandon_recovery();}
  if(error.empty()) {
    if(lower) {holding_=Holding::Empty;cargo_drugs_[0].clear();}
    // HOME shares POSTURE_OTHER with arbitrary poses. Preserve an already
    // admitted empty standby state. Task preparation still owns CARRY.
    const bool standby=!operator_recovery_->was_inhibited && arm_status_->extended &&
      arm_status_->posture==ArmStatus::POSTURE_OTHER && arm_status_->holding==ArmStatus::HOLDING_EMPTY &&
      !arm_status_->active_source && hardware_ok();
    motion_inhibited_=!lower && !standby && !ready_pose_ok();
    breakpoints_.clear();
  }
  operator_recovery_result_["status"]=error.empty()?"succeeded":"failed";
  operator_recovery_result_["error"]=error;
  operator_recovery_.reset();recovery_pending_=false;++recovery_sequence_;
  RCLCPP_INFO(get_logger(),"Operator recovery %s: %s",lower?"lower":"upper",error.empty()?"succeeded":error.c_str());
}
}  // namespace k1muse_manager
