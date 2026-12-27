#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <limits>

namespace k1muse_manager
{
namespace
{
struct MarkerBox
{
  double x{},y{},xmin{},xmax{},ymin{},ymax{};
  bool clipped{};

  bool read(const Json & corners,double width,double height)
  {
    if(!corners.is_array() || corners.size()!=4) {return false;}
    xmin=width;ymin=height;
    for(const auto & corner:corners) {
      if(!corner.is_array() || corner.size()!=2) {return false;}
      const double u=corner[0],v=corner[1];
      if(!std::isfinite(u) || !std::isfinite(v)) {return false;}
      if(u<0 || u>=width || v<0 || v>=height) {clipped=true;return false;}
      x+=u/4;y+=v/4;
      xmin=std::min(xmin,u);xmax=std::max(xmax,u);
      ymin=std::min(ymin,v);ymax=std::max(ymax,v);
    }
    return xmax>xmin && ymax>ymin;
  }

  void fill(vision_msgs::msg::Detection2D & detection) const
  {
    detection.bbox.center.position.x=x;detection.bbox.center.position.y=y;
    detection.bbox.size_x=xmax-xmin;detection.bbox.size_y=ymax-ymin;
  }
};

int64_t json_stamp(const Json & h)
{
  const auto sec=h.at("sec").get<int64_t>(), ns=h.at("nanosec").get<int64_t>();
  return sec<0 || sec>std::numeric_limits<int32_t>::max() || ns<0 || ns>=1000000000 ? 0 : sec*1000000000LL+ns;
}
}

Point3 TaskManagerNode::marker_in_base(const geometry_msgs::msg::Point & point) const
{
  // Camera-relative displacement expressed along base axes. No translation for centering.
  const auto & q=*config_.geometry.camera_rotation;
  const auto v=tf2::Matrix3x3(tf2::Quaternion(q[0],q[1],q[2],q[3]))*
    tf2::Vector3(point.x,point.y,point.z);
  return {v.x(),v.y(),v.z()};
}

void TaskManagerNode::move_to_marker(double forward,double lateral,double yaw,double turn,Phase next)
{
  const double distance=std::hypot(forward,lateral);
  const double scale=distance > .5 ? .5/distance : 1.;
  const double c=std::cos(yaw),s=std::sin(yaw);
  start_local((c*forward-s*lateral)*scale,(s*forward+c*lateral)*scale,next,turn,LocalPurpose::Qr);
}

void TaskManagerNode::on_cv(std_msgs::msg::String::ConstSharedPtr message)
{
  if(active_ && (active_->delivery_run || active_->restock)) {on_alignment_cv(message);return;}
  if(active_ && active_->is_survey()) {on_survey_cv(message);return;}
  auto t=active_;
  if(!t || !t->is_fetch || !t->cv_maybe || t->cancel || t->pause_requested || !t->error.empty()) {return;}
  try {
    const auto v=Json::parse(message->data);const auto & header=v.at("header");
    const int64_t ns=json_stamp(header.at("stamp"));
    if(ns<=t->cv_frame_stamp || !fresh(ns,config_.cv_frame_age) || !v.value("error",std::string()).empty()) {return;}
    const int width=v.at("image_width"),height=v.at("image_height");const std::string frame=header.at("frame_id");
    if(width<=0 || height<=0 || frame.empty()) {return;}
    if(t->left_confirmed && (width!=t->width || height!=t->height || frame!=t->image_frame)) {
      fail("camera profile/frame changed during fetch");return;
    }
    t->width=width;t->height=height;t->image_frame=frame;t->cv_frame_stamp=ns;
    Marker left,right;unsigned left_count=0,right_count=0;
    vision_msgs::msg::Detection2D endpoint_request;
    for(const auto & code:v.at("markers")) {
      const auto & id=code.at("id");
      if(!id.is_number_integer()) {continue;}
      std::string side;
      if(t->target.left_marker_id && id==*t->target.left_marker_id) {side="left";}
      else if(t->target.right_marker_id && id==*t->target.right_marker_id) {side="right";}
      else {continue;}
      MarkerBox box;
      if(!box.read(code.at("corners"),width,height)) {continue;}
      Marker marker{ns,box.xmin/width,box.xmax/width,box.x/width};
      if(side=="left") {left=marker;++left_count;} else {right=marker;++right_count;}
      if((side=="right")==t->locating_right) {
        endpoint_request.id=t->target.shelf_id+"/"+std::to_string(t->target.layer)+"/"+side;
        box.fill(endpoint_request);
        vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
        hypothesis.hypothesis.class_id="qr_"+side;hypothesis.hypothesis.score=1;
        endpoint_request.results={hypothesis};
      }
    }
    if(left_count==1) {t->left_marker=left;}
    if(right_count==1) {t->right_marker=right;}
    if(t->phase==Phase::Scan && (!t->left_confirmed || t->locating_right) &&
      (t->locating_right?right_count:left_count)==1 &&
      ns>t->barrier && t->pending==Pending::None && stopped() && hardware_ok()) {
      if(!t->search_ready) {
        if(!initialize_search_frame()) {return;}
        t->scan_elapsed=0;t->budget_tick=Clock::now();
        deadline(config_.qr_align_timeout,"left QR depth alignment timeout");
      }
      endpoint_request.header.frame_id=frame;endpoint_request.header.stamp.sec=ns/1000000000LL;
      endpoint_request.header.stamp.nanosec=ns%1000000000LL;
      D2 request;request.header=endpoint_request.header;request.detections.push_back(std::move(endpoint_request));
      if(qr_request_pub_) {qr_request_pub_->publish(request);}
    }
    if(t->left_confirmed && !t->right_reached && !t->locating_right && right_count==1 &&
      t->phase==Phase::Detect && (t->pending==Pending::Local || t->pending==Pending::None)) {
      const double error=t->camera_right_sign*(right.q-config_.framing.target_u);
      if(error<=config_.framing.tolerance_u) {
        // Seeing the marker starts measured positioning; it is not an end condition.
        t->locating_right=true;t->qr_moves=0;t->qr_travel=0;t->qr_point_stamp=0;
        t->scan_elapsed=0;t->budget_tick=Clock::now();
        t->next_phase=Phase::Scan;
        if(t->local_open) {stop_local();} else {settle(Phase::Scan);}
      }
    }
  } catch(const Json::exception & error) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Invalid marker observation: %s",error.what());}
}
void TaskManagerNode::on_qr_point(D3::ConstSharedPtr message)
{
  if(active_ && active_->delivery_run) {on_delivery_point(message);return;}
  if(active_ && active_->restock) {restock_align(message);return;}
  if(active_ && active_->is_survey()) {on_survey_qr(message);return;}
  auto t=active_;
  if(!t || !t->is_fetch || config_.no_qr || t->phase!=Phase::Scan || (t->left_confirmed && !t->locating_right) ||
    !t->search_ready || t->pending!=Pending::None || t->cancel || t->pause_requested ||
    !t->error.empty() || !stopped() || !hardware_ok()) {return;}
  const auto ns=stamp(message->header);
  if(ns<=t->barrier || ns<=t->qr_point_stamp || !fresh(ns,config_.cv_frame_age) ||
    message->header.frame_id!=t->image_frame || message->detections.size()!=1) {return;}
  const auto & detection=message->detections.front();
  if(detection.id!=t->target.shelf_id+"/"+std::to_string(t->target.layer)+(t->locating_right?"/right":"/left") ||
    detection.header!=message->header) {return;}
  const auto & p=detection.bbox.center.position;
  if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.z<=0) {return;}
  t->qr_point_stamp=ns;
  const double yaw=yaw_of(odom_->pose.pose.orientation);
  const double turn=warehouse_wrap(t->shelf_yaw-yaw);
  const double lateral=marker_in_base(p)[1];
  event("qr_depth","source_ns="+std::to_string(ns)+" lateral_m="+std::to_string(lateral));
  if(std::abs(lateral)<=config_.qr_lateral_tolerance && std::abs(turn)<=config_.yaw_tolerance) {
    if(t->locating_right) {
      t->locating_right=false;t->right_reached=true;t->boundary_wait=true;
      const auto & arrived=odom_->pose.pose.position;
      t->right_limit_m=(arrived.x-t->shelf_odom_x)*t->right_x+(arrived.y-t->shelf_odom_y)*t->right_y;
      if(qr_request_pub_) {qr_request_pub_->publish(D2{});}qr_point_sub_.reset();
      cancel_deadline();event("right_boundary_confirmed","depth aligned");
      t->barrier=now().nanoseconds();t->candidate={};t->locked_id.clear();
      enter(Phase::Detect,"right_end_observation");advance_fetch();return;
    }
    t->left_confirmed=true;
    // A measured left boundary replaces navigation's lateral error estimate.
    const auto & arrived=odom_->pose.pose.position;
    const double offset=(arrived.x-t->shelf_odom_x)*t->right_x+(arrived.y-t->shelf_odom_y)*t->right_y;
    t->shelf_odom_x+=offset*t->right_x;t->shelf_odom_y+=offset*t->right_y;
    t->inward_offset=(arrived.x-t->shelf_odom_x)*t->inward_x+(arrived.y-t->shelf_odom_y)*t->inward_y;
    t->search_offset=0;t->search_start_offset=0;
    if(qr_request_pub_) {qr_request_pub_->publish(D2{});}qr_point_sub_.reset();
    cancel_deadline();event("left_boundary_confirmed","depth aligned");
    enter(Phase::Detect,"yolo_search");advance_fetch();return;
  }
  const double correction=std::abs(lateral)>config_.qr_lateral_tolerance?lateral:0;
  if(t->qr_moves>=2 || t->qr_travel+std::abs(correction)>config_.qr_max_travel) {
    fail("left QR lateral correction/travel limit reached");return;
  }
  ++t->qr_moves;t->qr_travel+=std::abs(correction);
  start_local(-std::sin(yaw)*correction,std::cos(yaw)*correction,Phase::Scan,turn,LocalPurpose::Qr);
}

void TaskManagerNode::on_survey_cv(std_msgs::msg::String::ConstSharedPtr message)
{
  auto t=active_;auto & s=*t->survey_run;
  if(!s.observing || !s.initialized || !t->cv_maybe || t->cancel || !t->error.empty() ||
    !s.layer_error.empty() || s.index>=s.layer_indices.size()) {return;}
  try {
    const auto doc=Json::parse(message->data);const auto & h=doc.at("header");const auto & st=h.at("stamp");
    const auto ns=json_stamp(st);
    if(ns<=s.barrier || ns<=s.last_qr || !fresh(ns,config_.cv_frame_age) || !doc.value("error",std::string()).empty()) {return;}
    if(doc.at("image_width")!=t->width || doc.at("image_height")!=t->height || h.at("frame_id")!=t->image_frame) {survey_layer_failed("camera_profile_changed");return;}
    s.last_qr=ns;
    if(s.qr_request && !fresh(s.qr_request,config_.cv_frame_age)) {clear_survey_depth();}
    const bool start=s.phase==SurveyPhase::LocateStart;
    const bool sweep=s.phase==SurveyPhase::Sweep && t->pending==Pending::Local;
    const bool measuring=(start || s.phase==SurveyPhase::SettleEnd) && t->pending==Pending::None && stopped();
    if(s.qr_request || (!sweep && !measuring) || !hardware_ok() || ns<=s.stop_source) {return;}
    const auto & layer=survey_layer(s);const bool left=start?s.entry_left:!s.entry_left;
    const auto & marker=left?layer.left_qr:layer.right_qr;
    if(!marker || !marker->marker_id) {return;}
    D2 request;request.header.frame_id=t->image_frame;request.header.stamp.sec=ns/1000000000LL;request.header.stamp.nanosec=ns%1000000000LL;
    unsigned matches=0;
    for(const auto & code:doc.at("markers")) {
      if(!code.at("id").is_number_integer() || code.at("id")!=*marker->marker_id) {continue;}
      ++matches;
      MarkerBox box;
      if(!box.read(code.at("corners"),t->width,t->height)) {
        if(box.clipped) {s.view_clipped=true;}
        continue;
      }
      vision_msgs::msg::Detection2D d;d.header=request.header;const std::string side=left?"left":"right";
      d.id=layer.shelf_id+"/"+std::to_string(layer.layer)+"/"+side;
      box.fill(d);
      vision_msgs::msg::ObjectHypothesisWithPose result;result.hypothesis.class_id="qr_"+side;result.hypothesis.score=1;
      d.results={result};request.detections={d};
    }
    if(matches==1 && request.detections.size()==1) {
      s.qr_request=ns;qr_request_pub_->publish(request);
    }
  } catch(const Json::exception & e) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Invalid survey marker: %s",e.what());}
}

void TaskManagerNode::start_marker_alignment()
{
  auto t=active_;
  if(t->delivery_run && !t->delivery_run->budget_active) {
    t->delivery_run->budget_active=true;t->budget_tick=Clock::now();
    t->cv_frame_stamp=0;t->image_frame.clear();
    send_lift(config_.delivery.search_height-*config_.geometry.lift_zero_height_m,
      Phase::DeliveryLocate);return;
  }
  if(t->depth_mode!="marker") {depth_mode("marker",[this] {advance_business();});return;}
  if(!tf_buffer_ && (!t->delivery_run || !t->delivery_run->arm_from_camera)) {
    tf_buffer_=std::make_unique<tf2_ros::Buffer>(get_clock(),tf2::durationFromSec(2));
    tf_listener_=std::make_unique<tf2_ros::TransformListener>(*tf_buffer_,this,false);
  }
  if(!qr_request_pub_) {qr_request_pub_=create_publisher<D2>("/k1muse/perception/qr_depth/requests",rclcpp::QoS(1));}
  if(!qr_point_sub_) {qr_point_sub_=create_subscription<D3>("/k1muse/perception/qr_depth/points",rclcpp::QoS(1),
    [this](D3::ConstSharedPtr m) {on_qr_point(m);});}
  if(t->cv_maybe) {wait_marker_observation();return;}
  if(!inference_->idle()) {
    t->waiting_permit=true;deadline(config_.observation_timeout,"delivery CV permit timeout");return;
  }
  if(!cv_sub_) {cv_sub_=create_subscription<std_msgs::msg::String>("/k1muse/perception/cv/observations",rclcpp::QoS(1),
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_cv(m);});}
  t->waiting_permit=false;t->cv_maybe=true;t->pending=Pending::Service;const auto op=++t->operation;
  deadline(config_.service_timeout,"delivery CV start timeout");
  inference_->scan(true,t->id+":cv",[this,t,op](bool ok) {
    if(!matches(t,op)) {return;}cancel_deadline();
    if(operator_recovery_) {t->pending=Pending::None;advance_operator_recovery();return;}
    if(!ok) {
      if(!inference_->owns_scan(t->id+":cv")) {t->cv_maybe=false;t->pending=Pending::None;fail("delivery CV unavailable");}
      else {fail("delivery CV start unresolved",true);}return;
    }
    t->pending=Pending::None;t->barrier=now().nanoseconds();
    if(t->cancel || t->pause_requested || !t->error.empty()) {advance_business();return;}
    wait_marker_observation();
  });
}

void TaskManagerNode::wait_marker_observation()
{
  auto t=active_;t->barrier=now().nanoseconds();
  deadline(config_.observation_timeout,"delivery marker/depth observation timeout");
}

void TaskManagerNode::on_alignment_cv(std_msgs::msg::String::ConstSharedPtr message)
{
  auto t=active_;
  if((t->phase!=Phase::DeliveryLocate && t->phase!=Phase::DeliveryAlign && t->phase!=Phase::RestockAlign) ||
    t->pending!=Pending::None ||
    t->cancel || t->pause_requested || !t->error.empty() || !stopped() || !hardware_ok()) {return;}
  try {
    const auto v=Json::parse(message->data);
    if(!v.at("error").get<std::string>().empty()) {fail("delivery CV error: "+v.at("error").get<std::string>());return;}
    const auto & h=v.at("header");
    const auto ns=json_stamp(h.at("stamp"));
    const auto frame=h.at("frame_id").get<std::string>();
    const double width=v.at("image_width"),height=v.at("image_height");
    if(!fresh(ns,config_.cv_frame_age) || ns<=t->barrier || ns<=t->cv_frame_stamp ||
      frame.empty() || width<=0 || height<=0 || !std::isfinite(width) || !std::isfinite(height)) {return;}
    if(!t->image_frame.empty() && frame!=t->image_frame) {return;}
    t->image_frame=frame;t->cv_frame_stamp=ns;
    vision_msgs::msg::Detection2D detection;unsigned count=0;
    const bool restock_align=t->phase==Phase::RestockAlign;
    const auto marker_id=restock_align && t->restock->layer ?
      *t->restock->layer->geometry->left_qr->marker_id : config_.delivery.marker_id;
    for(const auto & code:v.at("markers")) {
      if(!code.at("id").is_number_integer() || code.at("id")!=marker_id) {continue;}
      ++count;
      MarkerBox box;
      if(!box.read(code.at("corners"),width,height)) {continue;}
      detection.id=restock_align?"restock_marker":config_.delivery.point_name+"/center";
      box.fill(detection);
    }
    if(count!=1 || detection.id.empty()) {
      return;
    }
    if(!restock_align) {
      auto & d=*t->delivery_run;
      if(!d.marker_seen) {d.marker_seen=true;deadline(config_.observation_timeout,"delivery marker depth timeout");}
      if(!d.arm_from_camera) {
        try {
          const auto arm=tf_buffer_->lookupTransform("arm_base",frame,tf2::TimePointZero).transform;
          const auto map=tf_buffer_->lookupTransform("odom",t->delivery_pose.header.frame_id,
            tf2_ros::fromRclcpp(rclcpp::Time(odom_->header.stamp)));
          const auto & goal=t->delivery_pose.pose.orientation;
          d.target_yaw=warehouse_wrap(yaw_of(goal)+yaw_of(map.transform.rotation));
          d.arm_from_camera=arm;
        }
        catch(const tf2::TransformException & e) {t->qr_context_error=e.what();return;}
        t->qr_context_error.clear();tf_listener_.reset();tf_buffer_.reset();
      }
    }
    D2 request;request.header.frame_id=frame;
    request.header.stamp.sec=ns/1000000000LL;request.header.stamp.nanosec=ns%1000000000LL;
    detection.header=request.header;vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
    hypothesis.hypothesis.class_id="qr_delivery";hypothesis.hypothesis.score=1;detection.results={hypothesis};
    request.detections.push_back(std::move(detection));qr_request_pub_->publish(request);
  } catch(const Json::exception & e) {
    RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Invalid delivery marker observation: %s",e.what());
  }
}

void TaskManagerNode::on_delivery_point(D3::ConstSharedPtr message)
{
  auto t=active_;auto & d=*t->delivery_run;
  if((t->phase!=Phase::DeliveryLocate && t->phase!=Phase::DeliveryAlign) || t->pending!=Pending::None ||
    t->cancel || t->pause_requested || !t->error.empty() || !d.arm_from_camera || !stopped() || !hardware_ok()) {return;}
  const int64_t ns=stamp(message->header);
  if(ns<=t->barrier || ns<=d.point_stamp || !fresh(ns,config_.cv_frame_age) ||
    message->header.frame_id!=t->image_frame || message->detections.size()!=1) {return;}
  const auto & detection=message->detections.front();
  if(detection.header!=message->header || detection.id!=config_.delivery.point_name+"/center" ||
    detection.results.empty() || detection.results.front().hypothesis.class_id!="qr_delivery") {return;}
  const auto & p=detection.bbox.center.position;
  if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.z<=0) {return;}
  update_budgets();
  if(d.elapsed>=config_.framing.timeout) {fail("delivery alignment budget exhausted");return;}
  d.point_stamp=ns;tf2::Transform rigid;tf2::fromMsg(*d.arm_from_camera,rigid);
  const auto marker=rigid*tf2::Vector3(p.x,p.y,p.z);
  const auto q=marker_in_base(p);
  const auto & c=config_.delivery;
  const double dz=marker.z()+c.offsets[0][2]-c.release_z,dx=q[0]-c.distance,dy=q[1];
  const double yaw=yaw_of(odom_->pose.pose.orientation);
  const double turn=warehouse_wrap(d.target_yaw-yaw);
  event("delivery_alignment","forward="+std::to_string(dx)+" lateral="+std::to_string(dy)+" lift="+std::to_string(dz)+" yaw="+std::to_string(turn));
  if(std::abs(dz)<=c.tolerance && std::abs(dx)<=c.tolerance && std::abs(dy)<=c.tolerance &&
    std::abs(turn)<=config_.yaw_tolerance) {
    for(size_t i=0;i<3;++i) {d.targets[i]={marker.x()+c.offsets[i][0],marker.y()+c.offsets[i][1],marker.z()+c.offsets[i][2]};}
    d.budget_active=false;
    stop_vision([this] {enter(Phase::DeliveryUnload,"delivery_unload");advance_delivery();});return;
  }
  if(d.adjustments>=config_.max_align) {fail("delivery alignment attempt limit");return;}
  ++d.adjustments;qr_request_pub_->publish(D2{});enter(Phase::DeliveryAlign,"delivery_align");
  d.marker_seen=false;
  if(std::abs(turn)>config_.yaw_tolerance) {
    start_local(0,0,Phase::DeliveryAlign,turn,LocalPurpose::Qr);return;
  }
  if(std::abs(dz)>c.tolerance) {send_lift(lift_status_->current_z+dz,Phase::DeliveryAlign);return;}
  move_to_marker(dx,dy,yaw,turn,Phase::DeliveryAlign);
}


void TaskManagerNode::restock_align(D3::ConstSharedPtr message)
{
  auto t=active_;auto & r=*t->restock;
  const auto ns=stamp(message->header);
  if(t->phase!=Phase::RestockAlign || t->pending!=Pending::None || t->cancel ||
    !t->error.empty() || !stopped() || !hardware_ok() || message->detections.size()!=1 ||
    message->header.frame_id!=t->image_frame || ns<=t->barrier ||
    !fresh(ns,config_.cv_frame_age)) {return;}
  const auto & detection=message->detections.front();
  if(detection.id!="restock_marker" || detection.header!=message->header) {return;}
  const auto & p=detection.bbox.center.position;
  if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.z<=0) {return;}
  try {
    const auto map=tf_buffer_->lookupTransform("odom",t->pose.header.frame_id,
      tf2_ros::fromRclcpp(rclcpp::Time(odom_->header.stamp)));
    r.yaw=warehouse_wrap(yaw_of(t->pose.pose.orientation)+yaw_of(map.transform.rotation));
    const auto marker=marker_in_base(p);
    const auto & base=odom_->pose.pose.position;const double yaw=yaw_of(odom_->pose.pose.orientation);
    const double turn=warehouse_wrap(r.yaw-yaw);
    const double front_edge_y=r.layer?r.layer->front_edge_y:0.0;
    const double desired=r.layer?config_.observation_distance-front_edge_y:config_.delivery.distance;
    const double forward=marker[0]-desired,lateral=marker[1];
    const double err=std::hypot(forward,lateral);
    event("restock_alignment","forward="+std::to_string(forward)+" lateral="+std::to_string(lateral)+
      " error_m="+std::to_string(err)+" yaw_rad="+std::to_string(turn));
    if(err>restock_config_.alignment_tolerance || std::abs(turn)>restock_config_.alignment_yaw_tolerance) {
      cancel_deadline();
      move_to_marker(forward,lateral,yaw,turn,Phase::RestockAlign);
      return;
    }
    r.optical_to_arm=tf_buffer_->lookupTransform("arm_base",message->header.frame_id,tf2::TimePointZero).transform;
    const auto & xy=*config_.geometry.camera_xy;
    const double x=xy[0]+marker[0],y=xy[1]+marker[1];
    const double marker_x=r.layer?r.layer->geometry->left_qr->x_m:0;
    r.ox=base.x+std::cos(yaw)*x-std::sin(yaw)*y-std::sin(r.yaw)*marker_x+std::cos(r.yaw)*front_edge_y;
    r.oy=base.y+std::sin(yaw)*x+std::cos(yaw)*y+std::cos(r.yaw)*marker_x+std::sin(r.yaw)*front_edge_y;
    r.camera_z=(r.layer?r.layer->geometry->left_qr->z_m:0)-marker[2];
    r.anchor_lift=lift_status_->current_z;r.frame=message->header.frame_id;
    if(!r.layer) {r.observe_x=base.x;r.observe_y=base.y;}
    cancel_deadline();t->barrier=now().nanoseconds();
    enter(Phase::RestockObserve,"restock_observe");advance_restock();
  } catch(const tf2::TransformException & e) {t->qr_context_error=e.what();}
}
}  // namespace k1muse_manager
