#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <limits>

namespace k1muse_manager
{
void TaskManagerNode::record_visual_frame(VisualFrame & frame,const std_msgs::msg::Header & header,size_t count)
{
  frame.source=stamp(header);frame.received=now().nanoseconds();frame.detections=count;
  if(frame.source>0 && frame.received>=frame.source) {
    const double age=(frame.received-frame.source)*1e-6;
    ++frame.age_samples;frame.age_sum_ms+=age;frame.age_max_ms=std::max(frame.age_max_ms,age);
  }
}
Json TaskManagerNode::vision_diagnostics(const Active & t) const
{
  const auto current=now().nanoseconds();
  const auto frame_json=[&](const VisualFrame & f) -> Json {
      return {{"source_ns",f.source},{"received_ns",f.received},{"detections",f.detections},{"status",f.status},
        {"age_at_receive_ms",f.source>0?Json((f.received-f.source)*1e-6):Json(nullptr)},
        {"age_now_ms",f.source>0?Json((current-f.source)*1e-6):Json(nullptr)},
        {"age_samples",f.age_samples},{"age_mean_ms",f.age_samples?Json(f.age_sum_ms/f.age_samples):Json(nullptr)},
        {"age_max_ms",f.age_samples?Json(f.age_max_ms):Json(nullptr)}};
    };
  const auto candidate_json=[&](const Candidate & c) -> Json {
      if(!c.valid) {return nullptr;}
      return {{"source_ns",c.stamp},{"id",c.id},{"frame",c.frame},{"class_id",c.class_id},{"q",c.q},{"score",c.score},
        {"age_ms",(current-c.stamp)*1e-6}};
    };
  const auto & s=t.candidate_summary;
  return {{"frame_2d",frame_json(t.frame_2d)},{"frame_3d",frame_json(t.frame_3d)},
    {"eligible",s.eligible},{"rejected",{{"identity",s.identity},{"class",s.wrong_class},{"score",s.low_score},
      {"box",s.invalid_box},{"roi",s.outside_roi},{"boundary",s.boundary}}},
    {"locked_id",t.locked_id},{"locked_reason",s.locked_reason},{"tracking_lost",t.tracking_lost},
    {"candidate",candidate_json(t.candidate)},{"last_valid_candidate",candidate_json(t.last_candidate)},
    {"point_pair_status",t.point_pair_status},{"last_point",t.last_point}};
}
void TaskManagerNode::update_budgets()
{
  auto t=active_; if(!t || (!t->is_fetch && !t->delivery_run)) {return;}
  const auto now=Clock::now(); const double dt=std::chrono::duration<double>(now-t->budget_tick).count();
  t->budget_tick=now;
  if(t->pause_requested || t->blocked) {return;}
  if(t->delivery_run) {if(t->delivery_run->budget_active) {t->delivery_run->elapsed+=dt;}return;}
  if(t->scan_started && (!t->left_confirmed || t->locating_right) && (t->phase==Phase::Scan || (t->phase==Phase::Settle && t->next_phase==Phase::Scan))) {t->scan_elapsed+=dt;}
  if(t->search_started && t->phase==Phase::Detect) {t->search_elapsed+=dt;}
  if(t->framing_started && (t->phase==Phase::Align ||
    ((t->phase==Phase::Settle || t->pending==Pending::Lift || t->pending==Pending::LiftStatus) && t->next_phase==Phase::Align))) {
    t->framing_elapsed+=dt;
  }
}
bool TaskManagerNode::stage_boundary(const std::string & name)
{
  auto t=active_;
  if(t->boundary_skip==name) {t->boundary_skip.clear();return false;}
  if(!breakpoints_.count(name)) {return false;}
  update_budgets(); t->pause_requested=true;t->paused_boundary=name;
  event("breakpoint",name);return true;
}
void TaskManagerNode::scan()
{
  if(active_->depth_mode != "both") {depth_mode("both", [this] {scan();});return;}

  auto t=active_;
  if(config_.no_qr) {
    if(t->search_ready) {enter(Phase::Detect,"yolo_search");advance_fetch();return;}
    if(!tf_buffer_) {
      tf_buffer_=std::make_unique<tf2_ros::Buffer>(get_clock(),tf2::durationFromSec(2.0));
      tf_listener_=std::make_unique<tf2_ros::TransformListener>(*tf_buffer_,this,false);
    }
    if(!camera_info_sub_) {
      update_budgets();
      const double remaining=config_.observation_timeout-t->scan_elapsed;
      if(remaining<=0) {fail("no-QR camera/TF preparation timeout");return;}
      t->scan_started=true;t->budget_tick=Clock::now();t->barrier=now().nanoseconds();
      deadline(remaining,"no-QR camera/TF preparation timeout");
      camera_info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>(
        "/k1muse/front_camera/color/camera_info",rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){on_camera_info(m);});
    }
    return;
  }
  if((!t->left_confirmed || t->locating_right) && !qr_point_sub_) {
    if(!qr_request_pub_) {qr_request_pub_=create_publisher<D2>("/k1muse/perception/qr_depth/requests",rclcpp::QoS(1));}
    qr_point_sub_=create_subscription<D3>("/k1muse/perception/qr_depth/points",rclcpp::QoS(1),
      [this](D3::ConstSharedPtr m){on_qr_point(m);});
  }
  auto wait_left = [this,t] {
      update_budgets();
      const double remaining=(t->search_ready?config_.qr_align_timeout:config_.observation_timeout)-t->scan_elapsed;
      if(remaining<=0) {fail("QR endpoint acquisition/alignment timeout");return;}
      deadline(remaining,"QR endpoint acquisition/alignment timeout");
    };
  if(t->cv_maybe) {
    if(t->left_confirmed && !t->locating_right) {if(t->phase==Phase::Scan) {enter(Phase::Detect,"yolo_search");}advance_fetch();}
    else {wait_left();}
    return;
  }
  if(!inference_->idle()) {
    if(!t->waiting_permit) {t->waiting_permit=true;deadline(config_.observation_timeout,"waiting for QR startup");}
    return;
  }
  if(!t->search_ready && !tf_buffer_) {
    tf_buffer_=std::make_unique<tf2_ros::Buffer>(get_clock(),tf2::durationFromSec(2.0));
    tf_listener_=std::make_unique<tf2_ros::TransformListener>(*tf_buffer_,this,false);
  }
  if(!cv_sub_) {cv_sub_=create_subscription<std_msgs::msg::String>("/k1muse/perception/cv/observations",rclcpp::QoS(1).reliable(),[this](std_msgs::msg::String::ConstSharedPtr m){on_cv(m);});}
  t->waiting_permit=false;t->pending=Pending::Service;const auto op=++t->operation;t->cv_maybe=true;
  deadline(config_.service_timeout,"CV start timeout");
  inference_->scan(true,t->id+":cv",[this,t,op,wait_left](bool ok) {
    if(!matches(t,op)) {return;}cancel_deadline();
    if(operator_recovery_) {t->pending=Pending::None;advance_operator_recovery();return;}
    if(!ok) {
      if(!inference_->owns_scan(t->id+":cv")) {t->cv_maybe=false;t->pending=Pending::None;fail("CV unavailable before acquisition");}
      else {t->blocked=true;t->error="CV start not acknowledged";event("blocked");}
      return;
    }
    t->pending=Pending::None;
    t->cv_frame_stamp=0;t->left_marker={};t->right_marker={};
    if(t->cancel || !t->error.empty() || t->pause_requested) {advance_fetch();return;}
    t->barrier=now().nanoseconds();t->scan_started=true;t->budget_tick=Clock::now();
    if(t->left_confirmed && !t->locating_right) {if(t->phase==Phase::Scan) {enter(Phase::Detect,"yolo_search");}advance_fetch();}
    else {wait_left();event("observing");}
  });
}
bool TaskManagerNode::initialize_search_frame()
{
  auto t=active_;
  if(!stopped() || !hardware_ok() || !config_.geometry.camera_xy) {return false;}
  // Both modes use configured shelf orientation; QR supplies identity, not pose.
  try {
    // Query the populated cache without the ROS timeout/polling overload.
    const auto transform=tf_buffer_->lookupTransform("odom","map",tf2_ros::fromRclcpp(rclcpp::Time(odom_->header.stamp)));
    if(!fresh(stamp(transform.header),config_.status_age)) {return false;}
    if((config_.approach.enabled || t->target.fetch->grasp=="top" || (arm_status_ && arm_status_->extended)) && !t->camera_from_arm) {
      t->camera_from_arm=tf_buffer_->lookupTransform(t->image_frame,"arm_base",tf2::TimePointZero).transform;
    }
    const auto & rq=transform.transform.rotation;
    const double inward=t->target.observation_pose->yaw_rad+2*std::atan2(rq.z,rq.w);
    t->inward_x=std::cos(inward);t->inward_y=std::sin(inward);
    t->right_x=t->inward_y;t->right_y=-t->inward_x;
    const auto & xy=*config_.geometry.camera_xy;const auto & goal=*t->target.observation_pose;
    const double gx=goal.x_m+std::cos(goal.yaw_rad)*xy[0]-std::sin(goal.yaw_rad)*xy[1];
    const double gy=goal.y_m+std::sin(goal.yaw_rad)*xy[0]+std::cos(goal.yaw_rad)*xy[1];
    const double a=2*std::atan2(rq.z,rq.w);
    const double expected_x=std::cos(a)*gx-std::sin(a)*gy+transform.transform.translation.x;
    const double expected_y=std::sin(a)*gx+std::cos(a)*gy+transform.transform.translation.y;
    const double yaw=2*std::atan2(odom_->pose.pose.orientation.z,odom_->pose.pose.orientation.w);
    // Freeze the observation line for the desired heading. Rotating the camera
    // lever arm must not become a fictitious lateral base-position error.
    const double actual_x=odom_->pose.pose.position.x+t->inward_x*xy[0]-t->inward_y*xy[1];
    const double actual_y=odom_->pose.pose.position.y+t->inward_y*xy[0]+t->inward_x*xy[1];
    const double initial_right=(actual_x-expected_x)*t->right_x+(actual_y-expected_y)*t->right_y;
    if(config_.approach.enabled || t->target.fetch->grasp=="top" || (arm_status_ && arm_status_->extended)) {
      t->initial_shelf_clearance=config_.observation_distance-
        ((actual_x-expected_x)*t->inward_x+(actual_y-expected_y)*t->inward_y);
      t->approach_limit=std::min(config_.approach.max_travel,
        std::max(0.0,t->initial_shelf_clearance-config_.approach.shelf_clearance));
    }
    const auto & q=*config_.geometry.camera_rotation;
    const tf2::Matrix3x3 rotation(tf2::Quaternion(q[0],q[1],q[2],q[3]));
    const auto camera_right=rotation*tf2::Vector3(1,0,0);
    const double rx=std::cos(yaw)*camera_right.x()-std::sin(yaw)*camera_right.y();
    const double ry=std::sin(yaw)*camera_right.x()+std::cos(yaw)*camera_right.y();
    const double projection=rx*t->right_x+ry*t->right_y;
    if(std::abs(projection)<.5) {fail("camera horizontal axis incompatible with shelf framing");return false;}
    t->camera_right_sign=projection>0?1:-1;t->shelf_yaw=inward;
    // Shift only the lateral origin: inward travel still starts at actual arrival.
    t->shelf_odom_x=odom_->pose.pose.position.x-initial_right*t->right_x;
    t->shelf_odom_y=odom_->pose.pose.position.y-initial_right*t->right_y;
    t->search_offset=initial_right;t->search_start_offset=std::min(0.0,initial_right);t->right_limit_m=*t->target.fetch->search_max_m;t->search_ready=true;
    t->qr_context_error.clear();
    event("shelf_reference","initial_camera_right_m="+std::to_string(initial_right)+
      " search_max_m="+std::to_string(*t->target.fetch->search_max_m));
  } catch(const tf2::TransformException & error) {t->qr_context_error=error.what();return false;}
  tf_listener_.reset();tf_buffer_.reset();
  return true;
}
void TaskManagerNode::on_camera_info(sensor_msgs::msg::CameraInfo::ConstSharedPtr message)
{
  if(active_ && active_->is_survey()) {on_survey_camera(message);return;}
  auto t=active_;
  if(!t || !config_.no_qr || !camera_info_sub_ || t->phase!=Phase::Scan || t->search_ready ||
    t->cancel || t->pause_requested || !t->error.empty() || t->pending!=Pending::None ||
    stamp(message->header)<=t->barrier || !fresh(stamp(message->header),config_.observation_age) ||
    !message->width || !message->height || message->header.frame_id.empty()) {return;}
  t->width=message->width;t->height=message->height;t->image_frame=message->header.frame_id;
  if(!initialize_search_frame()) {return;}
  camera_info_sub_.reset();cancel_deadline();
  event("qr_skipped","using configured shelf/search bounds; identity not scanned");
  enter(Phase::Detect,"yolo_search");advance_fetch();
}
void TaskManagerNode::vision_timer()
{
  if(!local_timer_) {local_timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{local_tick();});}
}
void TaskManagerNode::detect()
{
  if(active_->depth_mode!="both") {depth_mode("both",[this] {detect();});return;}
  auto t=active_;if(!t->search_ready || (!config_.no_qr && !t->cv_maybe)) {scan();return;}
  if(t->yolo_maybe) {if(t->phase==Phase::Detect || t->phase==Phase::Align) {vision_timer();}return;}
  if(!inference_->idle()) {
    if(!t->waiting_permit) {t->waiting_permit=true;deadline(config_.observation_timeout,"waiting for YOLO permit");}
    return;
  }
  if(stage_boundary("before:yolo_search")) {advance_fetch();return;}
  if(!detections_sub_) {detections_sub_=create_subscription<D2>("/k1muse/perception/detections",rclcpp::QoS(1).reliable(),[this](D2::ConstSharedPtr m){on_detections(m);});}
  if(!targets_sub_) {targets_sub_=create_subscription<D3>("/k1muse/perception/arm_targets",rclcpp::QoS(1).reliable(),[this](D3::ConstSharedPtr m){on_targets(m);});}
  t->waiting_permit=false;
  toggle_yolo(true,[this,t] {
    if(t->cancel || !t->error.empty() || t->pause_requested) {advance_fetch();return;}
    t->barrier=now().nanoseconds();t->candidate={};t->candidates.clear();t->targets.reset();
    t->search_started=true;t->budget_tick=Clock::now();cancel_deadline();
    if(t->phase==Phase::Detect || t->phase==Phase::Align) {vision_timer();}event("observing");
    if(t->phase==Phase::Grasp || t->phase==Phase::Recover) {advance_fetch();}
  });
}
void TaskManagerNode::search_next()
{
  // Continuous search is driven only by the existing 20 Hz local timer.
  auto t=active_;if(!t || t->pending!=Pending::None) {return;}
  open_local(LocalPurpose::Search);
}
void TaskManagerNode::resume_fetch_search(const std::string & reason,bool reject_track)
{
  auto t=active_;
  event("search_resumed","reason="+reason+" detection="+t->locked_id);
  if(reject_track && !t->locked_id.empty()) {t->rejected_fetch_tracks.insert(t->locked_id);}
  t->locked_id.clear();t->tracking_lost=false;t->coarse_lateral=false;
  t->candidate={};t->last_candidate={};t->last_point=nullptr;
  t->targets.reset();t->candidates.clear();t->target_stamp=0;t->waiting_point=false;
  update_budgets();
  t->framing_started=false;
  if(t->local_open) {t->next_phase=Phase::Detect;stop_local();return;}
  t->barrier=now().nanoseconds();
  if(t->probe_next_layer) {
    t->probe_next_layer=false;
    enter(Phase::TargetEntry,"next_layer_search_start");advance_fetch();return;
  }
  enter(Phase::Detect,"yolo_search");
  detect();
}
void TaskManagerNode::on_detections(D2::ConstSharedPtr message)
{
  if(active_ && active_->is_survey()) {on_survey_boxes(message);return;}
  auto t=active_;if(!t || !t->is_fetch || (t->phase!=Phase::Detect && t->phase!=Phase::Align) ||
    !t->search_ready || !t->yolo_maybe || t->cancel || t->pause_requested || !t->error.empty() ||
    (t->phase==Phase::Align && t->next_phase==Phase::Detect && t->pending==Pending::Service)) {return;}
  const auto ns=stamp(message->header);
  record_visual_frame(t->frame_2d,message->header,message->detections.size());
  auto & summary=t->candidate_summary;summary={};summary.locked_reason="not_evaluated";
  auto & status=t->frame_2d.status;
  if(ns<=t->barrier) {status="before_barrier";return;}
  if(ns<=t->candidate.stamp) {status="duplicate_or_late";return;}
  if(!fresh(ns,config_.observation_age) || !fresh(ns,config_.framing.max_frame_age)) {status="stale_or_future";return;}
  if(message->header.frame_id!=t->image_frame) {status="wrong_frame";return;}
  summary.locked_reason=t->locked_id.empty()?"not_locked":"not_in_frame";
  const auto & roi=*t->target.fetch->roi;Candidate best;best.stamp=ns;best.frame=message->header.frame_id;
  Candidate locked=best;
  const bool replacing=t->phase==Phase::Align && t->waiting_point && t->tracking_lost &&
    t->pending==Pending::None && !t->local_open && stopped() &&
    Clock::now()-t->lost_since>std::chrono::seconds(2);
  double rank=std::numeric_limits<double>::infinity();
  for(const auto & detection:message->detections) {
    const auto reject=[&](size_t & count,const char * reason) {
        ++count;if(!t->locked_id.empty() && detection.id==t->locked_id) {summary.locked_reason=reason;}
      };
    if(detection.id.empty() || detection.results.empty() || detection.header!=message->header) {reject(summary.identity,"identity");continue;}
    const auto & h=detection.results.front().hypothesis;const auto & b=detection.bbox;
    if(h.class_id!=t->expected_class) {reject(summary.wrong_class,"class");continue;}
    if(t->rejected_fetch_tracks.count(detection.id)) {continue;}
    if(!std::isfinite(h.score) || h.score<config_.confidence) {reject(summary.low_score,"score");continue;}
    if(!std::isfinite(b.center.position.x) || !std::isfinite(b.center.position.y) ||
      !std::isfinite(b.size_x) || !std::isfinite(b.size_y) || b.size_x<=0 || b.size_y<=0 ||
      b.center.theta!=0) {reject(summary.invalid_box,"box");continue;}
    if(b.center.position.x<roi[0]*t->width ||
      b.center.position.x>roi[2]*t->width || b.center.position.y<roi[1]*t->height ||
      b.center.position.y>roi[3]*t->height) {reject(summary.outside_roi,"roi");continue;}
    const double xmin=(b.center.position.x-b.size_x/2)/t->width, xmax=(b.center.position.x+b.size_x/2)/t->width;
    const auto close_marker=[&](const Marker & marker) {
        return marker.stamp>0 && std::abs(double(ns-marker.stamp))*1e-9<=config_.framing.max_frame_age;
      };
    if(close_marker(t->left_marker) && (t->camera_right_sign>0 ? xmin<t->left_marker.max_q : xmax>t->left_marker.min_q)) {reject(summary.boundary,"boundary");continue;}
    if(close_marker(t->right_marker) && (t->camera_right_sign>0 ? xmax>t->right_marker.min_q : xmin<t->right_marker.max_q)) {reject(summary.boundary,"boundary");continue;}
    if(replacing && detection.id!=t->locked_id) {
      if(t->candidates.size()==16) {t->candidates.pop_front();}
      t->candidates.push_back({ns,detection.id,message->header.frame_id,h.class_id,
        b.center.position.x/t->width,h.score,true});
    }
    ++summary.eligible;if(detection.id==t->locked_id) {summary.locked_reason="eligible";}
    const double q=b.center.position.x/t->width, order=q*t->camera_right_sign;
    if(detection.id==t->locked_id) {locked={ns,detection.id,message->header.frame_id,h.class_id,q,h.score,true};}
    if(order<rank || (order==rank && (h.score>best.score || (h.score==best.score && detection.id<best.id)))) {
      rank=order;best={ns,detection.id,message->header.frame_id,h.class_id,q,h.score,true};
    }
  }
  if(t->probe_next_layer && t->phase==Phase::Detect && t->pending==Pending::None &&
    t->locked_id.empty() && !best.valid) {
    resume_fetch_search("same_shelf_no_candidate");return;
  }
  if(t->locked_id.empty()) {
    // Do not reserve a box while traversing the lead-in before the search window.
    if(best.valid && (t->phase==Phase::Align || t->search_offset>=*t->target.fetch->search_min_m-config_.position_tolerance)) {
      t->locked_id=best.id;
      event("target_locked","detection="+best.id+" source_ns="+std::to_string(ns));
      observe_ocr({best.id});
    } else {best=locked;}
  } else if(locked.valid) {
    best=locked;
    if(t->tracking_lost) {event("target_reacquired","detection="+t->locked_id+" source_ns="+std::to_string(ns));}
    t->tracking_lost=false;
  } else {
    if(!t->tracking_lost) {
      t->tracking_lost=true;t->lost_since=Clock::now();++t->reacquisitions;
      t->candidates.clear();t->target_stamp=0;
      if(t->targets && stamp(t->targets->header)<ns) {t->targets.reset();}
      event("target_lost","detection="+t->locked_id+" source_ns="+std::to_string(ns));
    }
    // Once centered, a fresh frame can replace a lost track before fine alignment.
    const bool after_stop=t->phase==Phase::Align && t->waiting_point && !t->adjust.origin &&
      t->pending==Pending::None && !t->local_open;
    const bool search_switch=t->phase==Phase::Detect && (t->pending==Pending::None ||
      (t->pending==Pending::Local && t->local_purpose!=LocalPurpose::Approach)) &&
      Clock::now()-t->lost_since>std::chrono::seconds(2);
    if(best.valid && (after_stop || search_switch) && stopped()) {
      event("target_switched","from="+t->locked_id+" to="+best.id+" source_ns="+std::to_string(ns));
      t->locked_id=best.id;t->tracking_lost=false;
      observe_ocr({best.id});
      t->candidates.clear();t->target_stamp=0;t->camera_distance.reset();
    } else {best=locked;}
  }
  t->candidate=best;t->had_frame=true;
  if(t->phase==Phase::Align && t->waiting_point && t->tracking_lost && summary.eligible==0 &&
    !t->adjust.origin && t->pending==Pending::None && !t->local_open && stopped()) {
    if(t->probe_next_layer) {resume_fetch_search("initial_target_lost",false);return;}
    enter(Phase::Detect,"yolo_search");
    t->locked_id.clear();t->tracking_lost=false;t->waiting_point=false;t->framing_started=false;
    summary.locked_reason="not_locked";status="no_eligible_candidate";
    event("search_resumed","reason=initial_target_lost");
    return;
  }
  status=best.valid?"selected":t->tracking_lost?"reacquiring":summary.eligible?"search_lead_in":"no_eligible_candidate";
  if(best.valid) {t->last_candidate=best;summary.locked_reason="eligible";}
  if(t->waiting_point && t->phase==Phase::Align && best.valid && stopped()) {
    while(!t->candidates.empty() && !fresh(t->candidates.front().stamp,config_.observation_age)) {t->candidates.pop_front();}
    if(t->candidates.size()==16) {t->candidates.pop_front();}
    t->candidates.push_back(std::move(best));try_target_pair();
  } else if(replacing) {try_target_pair();}
}
void TaskManagerNode::on_targets(D3::ConstSharedPtr message)
{
  auto t=active_;
  if(t && t->restock) {
    if(!t->restock->layer && (t->phase==Phase::RestockObserve || t->phase==Phase::RestockPick) &&
      message->header.frame_id=="arm_base") {
      t->restock->targets=std::move(message);restock_pick();
    }
    return;
  }
  if(!t || !t->is_fetch || t->phase!=Phase::Align) {return;}
  record_visual_frame(t->frame_3d,message->header,message->detections.size());
  auto & status=t->frame_3d.status;status="not_ready";
  if(!t->waiting_point ||
    t->pending!=Pending::None || t->cancel || t->pause_requested || !t->error.empty()) {return;}
  if(message->header.frame_id!="arm_base") {status="wrong_frame";return;}
  if(stamp(message->header)<=t->barrier) {status="before_barrier";return;}
  if(!fresh(stamp(message->header),config_.observation_age)) {status="stale_or_future";return;}
  status=message->detections.empty()?"empty_depth":"accepted";
  if(!t->targets || stamp(message->header)>=stamp(t->targets->header)) {t->targets=std::move(message);}
  try_target_pair();
}
void TaskManagerNode::try_target_pair()
{
  auto t=active_;if(!t || t->phase!=Phase::Align || !t->waiting_point) {return;}
  const bool replacing=t->tracking_lost && !t->local_open &&
    Clock::now()-t->lost_since>std::chrono::seconds(2);
  t->point_pair_status=!t->targets?"no_3d":t->tracking_lost?"target_missing":
    !t->candidate.valid?"no_2d":"not_ready";
  if(!t->targets || t->pending!=Pending::None || t->pause_requested || t->cancel || !t->error.empty() ||
    (!replacing && (t->tracking_lost || !t->candidate.valid ||
      !fresh(t->candidate.stamp,config_.framing.max_frame_age))) || !stopped() || !hardware_ok()) {return;}
  const auto ns=stamp(t->targets->header);if(ns<=t->barrier || !fresh(ns,config_.observation_age)) {
    t->point_pair_status="expired_3d";return;
  }
  bool matched_stamp=false,blocked_replacement=false;Candidate chosen;Point3 surface{};
  double rank=std::numeric_limits<double>::infinity();
  for(const auto & candidate:t->candidates) {
    if((!replacing && candidate.id!=t->locked_id) || candidate.stamp!=ns || candidate.frame!=t->image_frame ||
      !fresh(candidate.stamp,config_.observation_age) || !fresh(candidate.stamp,config_.framing.max_frame_age)) {continue;}
    if(replacing && std::none_of(t->candidates.begin(),t->candidates.end(),[&](const Candidate & latest) {
        return latest.id==candidate.id && latest.stamp==t->candidate.stamp;
      })) {continue;}
    matched_stamp=true;
    for(const auto & detection:t->targets->detections) {
      if(detection.id!=candidate.id || detection.header!=t->targets->header || detection.results.empty() ||
        detection.results.front().hypothesis.class_id!=candidate.class_id) {continue;}
      const auto & p=detection.results.front().pose.pose.position;const Point3 point{p.x,p.y,p.z};
      if(!finite_point(point)) {continue;}
      if(replacing && (config_.approach.enabled || t->target.fetch->grasp=="top" || (arm_status_ && arm_status_->extended))) {
        DepthAlignment alignment;std::string error;
        if(!depth_alignment(point,alignment,error)) {blocked_replacement=true;continue;}
      }
      const double order=candidate.q*t->camera_right_sign;
      if(!chosen.valid || order<rank || (order==rank &&
        (candidate.score>chosen.score || (candidate.score==chosen.score && candidate.id<chosen.id)))) {
        chosen=candidate;surface=point;rank=order;
      }
    }
  }
  if(chosen.valid) {
    if(replacing && chosen.id!=t->locked_id) {
      event("target_switched","from="+t->locked_id+" to="+chosen.id+" source_ns="+std::to_string(ns));
      const auto latest=std::find_if(t->candidates.begin(),t->candidates.end(),[&](const Candidate & visible) {
          return visible.id==chosen.id && visible.stamp==t->candidate.stamp;
        });  // Guaranteed by the current-frame visibility check above.
      t->locked_id=chosen.id;t->tracking_lost=false;t->candidate=*latest;t->last_candidate=t->candidate;
      observe_ocr({chosen.id});
      t->candidate_summary.locked_reason="eligible";t->frame_2d.status="selected";
      t->candidates.clear();t->camera_distance.reset();
    }
    t->surface=surface;t->target_stamp=ns;t->point_pair_status="matched";
    t->last_point={{"source_ns",ns},{"id",chosen.id},{"arm_xyz",t->surface},
      {"age_at_select_ms",(now().nanoseconds()-ns)*1e-6}};
    event("target_selected","source_ns="+std::to_string(ns)+" detection="+chosen.id+" q="+std::to_string(chosen.q)+
      " arm_xyz="+std::to_string(surface[0])+","+std::to_string(surface[1])+","+std::to_string(surface[2]));
    t->waiting_point=false;align_or_plan();return;
  }
  if(t->probe_next_layer && matched_stamp) {
    resume_fetch_search("same_shelf_no_grasp_point",false);return;
  }
  t->point_pair_status=blocked_replacement?"replacement_outside_alignment_range":
    t->targets->detections.empty()?"empty_depth":matched_stamp?"no_matching_id_class":"no_matching_2d_stamp";
}
}  // namespace k1muse_manager
