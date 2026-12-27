#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <limits>
#include <stdexcept>

namespace k1muse_manager
{
namespace
{
double elapsed(Clock::time_point p) {return std::chrono::duration<double>(Clock::now()-p).count();}
}
void TaskManagerNode::start_survey_vision()
{
  auto t=active_;auto & s=*t->survey_run;
  if(t->depth_mode != "marker") {depth_mode("marker", [this] {start_survey_vision();});return;}
  if(!s.observing) {
    s.observing=true;s.barrier=now().nanoseconds();s.last_boxes=s.last_qr=s.entry_source=0;
    s.poses.clear();s.qr_request=0;s.entry_observed.reset();s.count_error.clear();s.view_clipped=false;
    s.counter.reset(survey_config_.confirmations,survey_config_.match_distance_m);
    s.phase_started=Clock::now();s.fx=0;t->width=t->height=0;t->image_frame.clear();
  }
  if(!tf_buffer_) {tf_buffer_=std::make_unique<tf2_ros::Buffer>(get_clock(),tf2::durationFromSec(2));
    tf_listener_=std::make_unique<tf2_ros::TransformListener>(*tf_buffer_,this,false);}
  if(!camera_info_sub_) {camera_info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>(
    "/k1muse/front_camera/color/camera_info",rclcpp::SensorDataQoS().keep_last(1),[this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){on_camera_info(m);});}
  if(!cv_sub_) {cv_sub_=create_subscription<std_msgs::msg::String>("/k1muse/perception/cv/observations",rclcpp::QoS(1),[this](std_msgs::msg::String::ConstSharedPtr m){on_cv(m);});}
  if(!qr_request_pub_) {qr_request_pub_=create_publisher<D2>("/k1muse/perception/qr_depth/requests",rclcpp::QoS(1));}
  if(!qr_point_sub_) {qr_point_sub_=create_subscription<D3>("/k1muse/perception/qr_depth/points",rclcpp::QoS(1),[this](D3::ConstSharedPtr m){on_qr_point(m);});}
  vision_timer();
  if(!t->cv_maybe) {
    if(!inference_->idle()) {t->waiting_permit=true;return;}
    t->waiting_permit=false;t->cv_maybe=true;t->pending=Pending::Service;const auto op=++t->operation;
    deadline(config_.service_timeout,"survey CV start acknowledgement timeout");
    inference_->scan(true,t->id+":cv",[this,t,op](bool ok) {
      if(!matches(t,op)) {return;}cancel_deadline();
      if(operator_recovery_) {t->pending=Pending::None;advance_operator_recovery();return;}
      if(!ok) {
        if(inference_->owns_scan(t->id+":cv")) {fail("survey CV start unresolved",true);}
        else {t->pending=Pending::None;t->cv_maybe=false;fail("survey CV unavailable");}return;
      }
      t->pending=Pending::None;advance_business();
    });return;
  }
  if(!t->yolo_maybe) {
    if(!inference_->idle()) {t->waiting_permit=true;return;}
    if(!detections_sub_) {detections_sub_=create_subscription<D2>("/k1muse/perception/detections",rclcpp::QoS(1),[this](D2::ConstSharedPtr m){on_detections(m);});}
    t->waiting_permit=false;toggle_yolo(true,[this]{advance_business();});return;
  }
  if(!s.initialized) {initialize_survey_frame();}
}
void TaskManagerNode::on_survey_camera(sensor_msgs::msg::CameraInfo::ConstSharedPtr m)
{
  auto t=active_;auto & s=*t->survey_run;if(!s.observing || t->cancel) {return;}
  if(!fresh(stamp(m->header),config_.observation_age) || m->width==0 || m->height==0 || m->header.frame_id.empty() ||
    !std::isfinite(m->k[0]) || !std::isfinite(m->k[4]) || !std::isfinite(m->k[2]) || !std::isfinite(m->k[5]) || m->k[0]<=0 || m->k[4]<=0) {return;}
  if(s.fx && (s.fx!=m->k[0] || s.fy!=m->k[4] || s.cx!=m->k[2] || s.cy!=m->k[5] ||
    t->width!=int(m->width) || t->height!=int(m->height) || t->image_frame!=m->header.frame_id)) {survey_layer_failed("camera_profile_changed");return;}
  if(!s.fx) {
    s.fx=m->k[0];s.fy=m->k[4];s.cx=m->k[2];s.cy=m->k[5];t->width=m->width;t->height=m->height;t->image_frame=m->header.frame_id;
    if(config_.geometry.camera_rotation) {
      const auto & q=*config_.geometry.camera_rotation;const tf2::Matrix3x3 r(tf2::Quaternion(q[0],q[1],q[2],q[3]));
      for(size_t j=0;j<3;++j) {
        s.projection[j]=r[j][0]/s.fx;s.projection[3+j]=r[j][1]/s.fy;
        s.projection[6+j]=r[j][2]-s.cx*r[j][0]/s.fx-s.cy*r[j][1]/s.fy;
      }
    }
  }
  if(s.phase==SurveyPhase::LocateStart && t->pending==Pending::None) {advance_survey();}
}
bool TaskManagerNode::initialize_survey_frame()
{
  auto t=active_;auto & s=*t->survey_run;
  if(!s.fx || !tf_buffer_ || !odom_ || !stopped() || !config_.geometry.camera_rotation || !config_.geometry.camera_xy) {return false;}
  try {
    const auto tf=tf_buffer_->lookupTransform("odom","map",tf2_ros::fromRclcpp(rclcpp::Time(odom_->header.stamp)));
    if(!fresh(stamp(tf.header),config_.status_age)) {return false;}
    const auto & l=survey_layer(s);const auto & p=s.entry_left?*l.left_pose:*l.right_pose;
    const double a=p.yaw_rad+2*std::atan2(tf.transform.rotation.z,tf.transform.rotation.w);
    t->inward_x=std::cos(a);t->inward_y=std::sin(a);t->right_x=t->inward_y;t->right_y=-t->inward_x;t->shelf_yaw=a;
    t->shelf_odom_x=odom_->pose.pose.position.x;t->shelf_odom_y=odom_->pose.pose.position.y;t->inward_offset=0;
    s.initialized=true;return true;
  } catch(const tf2::TransformException &) {return false;}
}
bool TaskManagerNode::survey_pose(int64_t ns,SurveyRun::PoseSample & p) const
{
  const auto & s=*active_->survey_run;if(!s.initialized || s.poses.size()<2) {return false;}
  const auto upper=std::lower_bound(s.poses.begin(),s.poses.end(),ns,[](const auto & p,int64_t stamp){return p.ns<stamp;});
  if(upper==s.poses.end()) {return false;}
  p=*upper;
  if(p.ns!=ns) {
    if(upper==s.poses.begin()) {return false;}const auto & a=*std::prev(upper);
    if((upper->ns-a.ns)*1e-9>config_.status_age) {return false;}
    const double f=double(ns-a.ns)/double(upper->ns-a.ns);p={ns,a.x+f*(p.x-a.x),a.y+f*(p.y-a.y),a.yaw+f*warehouse_wrap(p.yaw-a.yaw)};
  }
  return true;
}
double TaskManagerNode::survey_camera_position(const SurveyRun::PoseSample & p) const
{
  const auto & t=*active_;const auto & c=*config_.geometry.camera_xy;
  const double x=p.x+std::cos(p.yaw)*c[0]-std::sin(p.yaw)*c[1];
  const double y=p.y+std::sin(p.yaw)*c[0]+std::cos(p.yaw)*c[1];
  return (x-t.shelf_odom_x)*t.right_x+(y-t.shelf_odom_y)*t.right_y;
}
void TaskManagerNode::on_survey_boxes(D2::ConstSharedPtr message)
{
  auto t=active_;auto & s=*t->survey_run;if(!s.observing || !t->yolo_maybe || t->cancel || !t->error.empty()) {return;}
  const auto ns=stamp(message->header);record_visual_frame(t->frame_2d,message->header,message->detections.size());
  if(ns<=s.barrier || ns<=s.last_boxes || !fresh(ns,config_.observation_age) || message->header.frame_id!=t->image_frame) {return;}
  SurveyRun::PoseSample p;
  if(!survey_pose(ns,p)) {return;}
  if(s.last_boxes && (ns-s.last_boxes)*1e-9>survey_config_.frame_gap &&
    std::hypot(p.x-s.gap_x,p.y-s.gap_y)>survey_config_.frame_gap_distance && s.count_error.empty()) {
    s.count_error="coverage_gap";
    event("coverage_gap", "source_gap_sec="+std::to_string((ns-s.last_boxes)*1e-9)+
      " distance_m="+std::to_string(std::hypot(p.x-s.gap_x,p.y-s.gap_y)));
  }
  s.last_boxes=ns;s.gap_x=p.x;s.gap_y=p.y;
  const bool counting=s.count_error.empty() && s.entry_source && ns>s.entry_source;
  std::vector<double> positions;
  std::array<double,3> inward_ray{},right_ray{};
  double camera_right=0,depth=0;
  if(counting && !message->detections.empty()) {
    positions.reserve(message->detections.size());
    const double co=std::cos(p.yaw),si=std::sin(p.yaw);
    const auto & c=*config_.geometry.camera_xy;
    const double dx=p.x-t->shelf_odom_x+co*c[0]-si*c[1];
    const double dy=p.y-t->shelf_odom_y+si*c[0]+co*c[1];
    camera_right=dx*t->right_x+dy*t->right_y;
    depth=s.plane_depth-(dx*t->inward_x+dy*t->inward_y);
    // Express the two shelf axes in the source base frame and project them onto pixel rays.
    const double nx=co*t->inward_x+si*t->inward_y,ny=-si*t->inward_x+co*t->inward_y;
    const double ex=co*t->right_x+si*t->right_y,ey=-si*t->right_x+co*t->right_y;
    for(size_t i=0;i<3;++i) {
      inward_ray[i]=s.projection[3*i]*nx+s.projection[3*i+1]*ny;
      right_ray[i]=s.projection[3*i]*ex+s.projection[3*i+1]*ey;
    }
  }
  std::vector<std::string> new_ids;
  const auto & roi=survey_config_.roi;
  const auto & class_id=survey_layer(s).class_id;
  for(const auto & d:message->detections) {
    if(d.header!=message->header || d.id.empty() || d.results.empty()) {continue;}
    if(d.id.rfind("frame/",0)==0) {fail("survey_requires_tracker: enable use_tracker in YOLO configuration");return;}
    const auto & h=d.results.front().hypothesis;const auto & b=d.bbox;const auto & c=b.center.position;
    if(h.class_id!=class_id || !std::isfinite(h.score) || h.score<config_.confidence ||
      !std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(b.size_x) || !std::isfinite(b.size_y) ||
      b.size_x<=0 || b.size_y<=0 || b.center.theta!=0 || c.x<roi[0]*t->width || c.x>roi[2]*t->width || c.y<roi[1]*t->height || c.y>roi[3]*t->height) {continue;}
    if(enable_ocr_ && s.ocr_seen.insert(d.id).second) {new_ids.push_back(d.id);}
    if(!counting || c.x-b.size_x/2<=0 || c.x+b.size_x/2>=t->width ||
      c.y-b.size_y/2<=0 || c.y+b.size_y/2>=t->height) {continue;}
    const double inward=inward_ray[0]*c.x+inward_ray[1]*c.y+inward_ray[2];
    if(inward<=0) {continue;}
    const double along=right_ray[0]*c.x+right_ray[1]*c.y+right_ray[2];
    const double scale=depth/inward;
    const double position=camera_right+scale*along;
    if(scale>0 && std::isfinite(position)) {positions.push_back(position);}
  }
  if(s.phase==SurveyPhase::LocateStart) {
    const double entry=(s.left_to_right?1:-1)*survey_camera_position(p);
    s.entry_observed=s.entry_observed?std::min(*s.entry_observed,entry):entry;
  }
  if(counting) {s.counter.observe_boxes(ns,std::move(positions));}
  if(enable_ocr_) {observe_ocr(new_ids);}
  survey_feedback();
  if(s.phase==SurveyPhase::ObserveStart || s.phase==SurveyPhase::Finalize || s.phase==SurveyPhase::Recovery) {advance_survey();}
}
void TaskManagerNode::clear_survey_depth()
{
  auto & s=*active_->survey_run;
  if(!s.qr_request) {return;}
  s.qr_request=0;
  if(qr_request_pub_) {qr_request_pub_->publish(D2{});}
}
void TaskManagerNode::on_survey_qr(D3::ConstSharedPtr message)
{
  auto t=active_;auto & s=*t->survey_run;
  const auto ns=stamp(message->header);
  if(!s.observing || !s.initialized || !s.qr_request || ns!=s.qr_request ||
    message->header.frame_id!=t->image_frame) {return;}
  clear_survey_depth(); // Empty/invalid results also release this source-frame request.
  if(ns<=s.barrier || ns<=t->qr_point_stamp || !fresh(ns,config_.cv_frame_age) ||
    t->cancel || !t->error.empty() || !s.layer_error.empty() || !hardware_ok()) {return;}
  t->qr_point_stamp=ns;
  const bool start=s.phase==SurveyPhase::LocateStart;
  const bool sweep=s.phase==SurveyPhase::Sweep && t->pending==Pending::Local;
  if(!sweep && (!(start || s.phase==SurveyPhase::SettleEnd) || t->pending!=Pending::None || !stopped())) {return;}
  if(message->detections.size()!=1) {return;}
  const auto & l=survey_layer(s);const bool left=start?s.entry_left:!s.entry_left;
  const std::string side=left?"left":"right";const auto & d=message->detections.front();const auto & p=d.bbox.center.position;
  if(d.header!=message->header || d.id!=l.shelf_id+"/"+std::to_string(l.layer)+"/"+side ||
    d.results.empty() || d.results.front().hypothesis.class_id!="qr_"+side ||
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.z<=0) {return;}
  SurveyRun::PoseSample source;if(!survey_pose(ns,source)) {return;}
  const auto v=marker_in_base(p);
  const double co=std::cos(source.yaw),si=std::sin(source.yaw);
  const double vx=co*v[0]-si*v[1],vy=si*v[0]+co*v[1];
  const double offset=vx*t->right_x+vy*t->right_y;
  const double boundary=survey_camera_position(source)+offset;
  if(!std::isfinite(boundary)) {return;}
  const SurveyRun::PoseSample current{stamp(odom_->header),odom_->pose.pose.position.x,
    odom_->pose.pose.position.y,yaw_of(odom_->pose.pose.orientation)};
  const double delta=boundary-survey_camera_position(current);
  if(!sweep && std::abs(offset)<=config_.qr_lateral_tolerance) {
    s.counter.set_boundary(left,boundary);
    event("endpoint_aligned",side+" position_m="+std::to_string(boundary)+" residual_m="+std::to_string(offset));
    if(start) {
      const auto & c=*config_.geometry.camera_xy;
      const double dx=source.x-t->shelf_odom_x+co*c[0]-si*c[1]+vx;
      const double dy=source.y-t->shelf_odom_y+si*c[0]+co*c[1]+vy;
      s.plane_depth=dx*t->inward_x+dy*t->inward_y;
      s.entry_source=ns;
      s.sweep_origin=boundary;
      if(!s.count_error.empty()) {
        s.count_error.clear();s.entry_observed.reset();
        s.barrier=now().nanoseconds();s.last_boxes=0;
      }
      enter_survey(SurveyPhase::ObserveStart);advance_survey();
    } else {
      s.end_aligned=true;enter_survey(SurveyPhase::Finalize);advance_survey();
    }
    return;
  }
  if(t->qr_moves>=2 || t->qr_travel+std::abs(delta)>config_.qr_max_travel) {survey_layer_failed("qr_alignment_limit");return;}
  ++t->qr_moves;t->qr_travel+=std::abs(delta);
  event("endpoint_move",side+" source_ns="+std::to_string(ns)+" delta_m="+std::to_string(delta));
  if(sweep) {
    // Keep the open local leg: no stop/handshake just because the marker appeared.
    enter_survey(SurveyPhase::SettleEnd);s.next=SurveyPhase::SettleEnd;
    t->local_purpose=LocalPurpose::Qr;
    t->move_x=current.x+delta*t->right_x;t->move_y=current.y+delta*t->right_y;t->move_yaw=t->shelf_yaw;
    local_tick();
  } else {
    s.next=s.phase;
    start_local(delta*t->right_x,delta*t->right_y,Phase::Scan,warehouse_wrap(t->shelf_yaw-current.yaw),LocalPurpose::Qr);
  }
}
void TaskManagerNode::survey_local_tick()
{
  auto t=active_;auto & s=*t->survey_run;
  if(t->pending==Pending::Service) {if(t->local_open) {zero_local();}return;}
  if(t->cancel || !t->error.empty()) {if(t->local_open) {stop_local();}else {advance_survey();}return;}
  if(t->pending!=Pending::None && t->pending!=Pending::Local) {return;}
  if(!hardware_ok() || !odom_ || !fresh(stamp(odom_->header),config_.status_age)) {fail("survey feedback stale/faulted");return;}
  if(!s.layer_error.empty() && s.phase!=SurveyPhase::Recovery) {if(t->local_open) {stop_local();}else {advance_survey();}return;}
  if(s.qr_request && !fresh(s.qr_request,config_.cv_frame_age)) {clear_survey_depth();}
  if(s.phase==SurveyPhase::Recovery) {advance_survey();return;}
  if(s.phase==SurveyPhase::LocateStart && !s.initialized) {initialize_survey_frame();}
  if((s.phase==SurveyPhase::LocateStart || s.phase==SurveyPhase::SettleEnd) && elapsed(s.qr_started)>config_.qr_align_timeout) {survey_layer_failed("qr_observation_timeout");return;}
  if(!t->local_open) {if(s.phase==SurveyPhase::Finalize) {advance_survey();}return;}
  const auto & p=odom_->pose.pose.position;const double a=yaw_of(odom_->pose.pose.orientation);
  if(std::hypot(p.x-t->previous_x,p.y-t->previous_y)>.30 || std::abs(warehouse_wrap(a-t->previous_yaw))>.6) {fail("odometry jumped during survey");return;}
  t->previous_x=p.x;t->previous_y=p.y;t->previous_yaw=a;
  double x=0,y=0,turn=0;
  if(t->local_purpose!=LocalPurpose::SurveySweep) {
    x=t->move_x-p.x;y=t->move_y-p.y;turn=warehouse_wrap(t->move_yaw-a);
    if(std::hypot(x,y)<=config_.position_tolerance && std::abs(turn)<=config_.yaw_tolerance) {stop_local();return;}
  } else {
    const auto & l=survey_layer(s);const double width=l.right_qr->x_m-l.left_qr->x_m;
    const double budget=(width+2*survey_config_.edge_adjust)/s.sweep_speed+2*config_.observation_timeout;
    if(elapsed(s.sweep_started)>budget) {survey_layer_failed("sweep_timeout");return;}
    const SurveyRun::PoseSample current{stamp(odom_->header),p.x,p.y,a};
    const double progress=(survey_camera_position(current)-s.sweep_origin)*(s.left_to_right?1:-1);
    if(progress>width+survey_config_.edge_adjust+config_.position_tolerance) {survey_layer_failed("end_boundary_missing");return;}
    const double drift=(p.x-t->shelf_odom_x)*t->inward_x+(p.y-t->shelf_odom_y)*t->inward_y;
    const double remaining=std::max(0.0,width+survey_config_.edge_adjust-progress);
    const double inward=std::clamp(-drift,-s.sweep_speed,s.sweep_speed);
    if(remaining<=config_.position_tolerance) {
      if(s.qr_request) {zero_local();return;}
      survey_layer_failed("end_boundary_missing");return;
    }
    const double along=std::min(s.sweep_speed,remaining/.05)*(s.left_to_right?1:-1);
    x=along*t->right_x+inward*t->inward_x;y=along*t->right_y+inward*t->inward_y;turn=warehouse_wrap(t->shelf_yaw-a);
  }
  const double n=std::hypot(x,y),speed=(t->local_purpose==LocalPurpose::SurveySweep || s.phase==SurveyPhase::SettleEnd)?s.sweep_speed:config_.speed;
  if(t->local_purpose==LocalPurpose::Qr && n>config_.position_tolerance) {
    const double limited=std::min({speed,std::max(n,.02),n/.05});x*=limited/n;y*=limited/n;
  } else if(n>speed) {x*=speed/n;y*=speed/n;}
  geometry_msgs::msg::TwistStamped cmd;cmd.header.stamp=now();cmd.header.frame_id="base_link";
  cmd.twist.linear.x=std::cos(a)*x+std::sin(a)*y;cmd.twist.linear.y=-std::sin(a)*x+std::cos(a)*y;
  cmd.twist.angular.z=std::clamp(turn,-config_.yaw_speed,config_.yaw_speed);local_pub_->publish(cmd);
}
void TaskManagerNode::survey_local_finished()
{
  auto t=active_;auto & s=*t->survey_run;s.stop_source=stamp(odom_->header);
  if(t->cancel || !t->error.empty()) {advance_survey();return;}
  clear_survey_depth();
  if(s.next==SurveyPhase::ObserveStart && s.edge_adjusted) {
    s.counter.reset(survey_config_.confirmations,survey_config_.match_distance_m);
    s.counter.set_boundary(s.entry_left,s.sweep_origin);s.count_error.clear();
    s.barrier=now().nanoseconds();s.last_boxes=s.last_qr=0;
  }
  enter_survey(s.next);vision_timer();advance_survey();
}
}  // namespace k1muse_manager
