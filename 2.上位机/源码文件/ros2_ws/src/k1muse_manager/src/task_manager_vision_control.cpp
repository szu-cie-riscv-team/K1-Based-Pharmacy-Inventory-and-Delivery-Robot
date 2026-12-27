#include "k1muse_manager/task_manager_node_impl.hpp"

namespace k1muse_manager
{
void TaskManagerNode::depth_mode(const std::string & mode, std::function<void()> done)
{
  auto t = active_;
  if (t->depth_mode == mode) {done(); return;}
  t->pending = Pending::Service; const auto sequence = ++t->operation;
  // Keep ownership on an uncertain alignment/mode transition, like the visual permits.
  t->depth_mode = "unresolved";
  if (!depth_control_ || !depth_control_->service_is_ready()) {
    fail("depth control unavailable", true); return;
  }
  auto request = std::make_shared<Control::Request>();
  request->client_id = "task_manager"; request->operation = "set_mode";
  request->request_id = t->id + ":depth:" + std::to_string(sequence);
  request->arguments = Json{{"mode", mode}}.dump();
  deadline(std::max(5.0, config_.service_timeout), "depth mode acknowledgement timeout");
  try {depth_control_->async_send_request(request,
    [this,t,sequence,mode,done](rclcpp::Client<Control>::SharedFuture future) {
      if (!matches(t,sequence)) {return;}
      cancel_deadline();
      const auto response = future.get();
      if(operator_recovery_) {
        t->pending=Pending::None;
        if(response->accepted) {t->depth_mode=mode;}
        advance_operator_recovery();return;
      }
      if (!response->accepted) {fail("depth mode rejected: " + response->error, true); return;}
      t->depth_mode = mode; t->pending = Pending::None; done();
    });
  } catch (const std::exception & error) {fail(error.what(),true);}
}
void TaskManagerNode::toggle_yolo(bool enabled, std::function<void()> done)
{
  auto t=active_;
  const auto mode = t->is_survey() ? "marker" : "both";
  if (enabled && t->depth_mode != mode) {
    depth_mode(mode, [this,enabled,done] {toggle_yolo(enabled,done);}); return;
  }
  t->pending=Pending::Service; auto op=++t->operation;
  if (enabled) {t->yolo_maybe=true;t->tracking_lost=false;}
  if (!yolo_->service_is_ready()) {
    if(enabled) {t->yolo_maybe=false;t->pending=Pending::None;}
    fail("YOLO control unavailable",!enabled);return;
  }
  auto req=std::make_shared<Toggle::Request>(); req->data=enabled;
  deadline(config_.service_timeout,"YOLO acknowledgement timeout");
  try {yolo_->async_send_request(req,[this,t,op,enabled,done](rclcpp::Client<Toggle>::SharedFuture f) {
    if (!matches(t,op)) {return;} cancel_deadline();
    const auto r=f.get();
    if(operator_recovery_) {t->pending=Pending::None;advance_operator_recovery();return;}
    if (!r->success) {
      t->blocked=true;if(t->error.empty()) {t->error=r->message;}capture_failure();event("blocked","reason="+r->message);return;
    }
    t->pending=Pending::None; t->blocked=false;
    if (!enabled) {t->yolo_maybe=false;detections_sub_.reset();targets_sub_.reset();t->candidates.clear();t->targets.reset();t->candidate={};
      if(t->pause_requested) {t->tracking_lost=false;}} // Preserve terminal loss evidence for last_result.
    done();
  });} catch (const std::exception & e) {fail(e.what(),true);}
}
void TaskManagerNode::stop_vision(std::function<void()> done)
{
  auto t=active_;
  if(local_timer_) {local_timer_->cancel();local_timer_.reset();}
  if(t->is_survey()) {t->survey_run->qr_request=0;}
  if(qr_point_sub_) {
    qr_request_pub_->publish(D2{});
    qr_point_sub_.reset();
  }
  camera_info_sub_.reset();tf_listener_.reset();tf_buffer_.reset();
  if (t->yolo_maybe) {toggle_yolo(false,[this,done]{stop_vision(done);});}
  else if (t->cv_maybe) {stop_cv([this,done]{stop_vision(done);});}
  else if (t->depth_mode != "off") {depth_mode("off", [this,done] {stop_vision(done);});}
  else {done();}
}

void TaskManagerNode::stop_cv(std::function<void()> done)
{
  auto t=active_;
  if(qr_point_sub_) {qr_request_pub_->publish(D2{});qr_point_sub_.reset();}
  t->pending=Pending::Service; const auto op=++t->operation;
  deadline(config_.service_timeout,"CV close timeout");
  inference_->scan(false,t->id+":cv",[this,t,op,done](bool ok) {
    if (!matches(t,op)) {return;}cancel_deadline();
    if(operator_recovery_) {t->pending=Pending::None;advance_operator_recovery();return;}
    if (!ok) {fail("CV close not acknowledged",true);return;}
    t->cv_maybe=false;cv_sub_.reset();t->pending=Pending::None;t->blocked=false;done();
  });
}
}  // namespace k1muse_manager
