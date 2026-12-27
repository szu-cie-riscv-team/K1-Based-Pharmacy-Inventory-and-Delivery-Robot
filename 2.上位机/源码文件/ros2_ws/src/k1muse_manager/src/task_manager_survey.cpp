#include "k1muse_manager/task_manager_node_impl.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <limits>
#include <stdexcept>

namespace k1muse_manager
{
namespace
{
Pose pose(const WarehousePose & p)
{
  Pose result;result.header.frame_id="map";result.pose.position.x=p.x_m;result.pose.position.y=p.y_m;
  result.pose.orientation.z=std::sin(p.yaw_rad/2);result.pose.orientation.w=std::cos(p.yaw_rad/2);return result;
}
}
SurveyConfig load_survey_config(const std::string & file)
{
  const auto n=YAML::LoadFile(file);SurveyConfig c;
  c.enabled=n["enabled"].as<bool>(false);c.fallback_class=n["class_id"].as<std::string>("");
  if(n["roi"]) {if(n["roi"].size()!=4) {throw std::runtime_error("survey_roi_invalid");}
    for(size_t i=0;i<4;++i) {c.roi[i]=n["roi"][i].as<double>();}}
  const auto integer=[&](const char * key,unsigned fallback) {
    if(!n[key]) {return fallback;}const auto s=n[key].Scalar();
    if(s.empty() || s.find_first_not_of("0123456789")!=std::string::npos) {throw std::runtime_error("survey_integer_invalid");}
    return n[key].as<unsigned>();
  };
  c.confirmations=integer("confirm_observations",2);c.max_rescans=integer("max_rescans",1);
  const auto number=[&](const char * key,double fallback) {const double v=n[key].as<double>(fallback);
      if(!std::isfinite(v)) {throw std::runtime_error("survey_nonfinite");}return v;};
  if(c.enabled) {
    c.match_distance_m=number("match_distance_m",0);
    if(c.match_distance_m<=0) {throw std::runtime_error("survey_match_distance_m_required");}
  }
  c.frame_gap=number("max_frame_gap_sec",1.0);
  c.frame_gap_distance=number("max_frame_gap_distance_m",.02);
  c.edge_adjust=number("edge_adjust_max_m",.03);c.distance_step=number("distance_adjust_step_m",.03);
  if(n["sweep_speed_mps"] && !n["sweep_speed_mps"].IsNull()) {
    c.sweep_speed=number("sweep_speed_mps",0);
    if(*c.sweep_speed<=0 || *c.sweep_speed>.20) {throw std::runtime_error("survey_sweep_speed_invalid");}
  }
  for(auto v:c.roi) {if(!std::isfinite(v) || v<0 || v>1) {throw std::runtime_error("survey_roi_invalid");}}
  if(c.roi[0]>=c.roi[2] || c.roi[1]>=c.roi[3] || !c.confirmations ||
    c.max_rescans>1 || c.frame_gap<=0 || c.frame_gap_distance<=0 || c.edge_adjust<0 || c.distance_step<0)
  {throw std::runtime_error("survey_config_invalid");}
  if(n["distance_range_m"] && !n["distance_range_m"].IsNull()) {
    if(n["distance_range_m"].size()!=2) {throw std::runtime_error("survey_distance_range_invalid");}
    std::array<double,2> range{n["distance_range_m"][0].as<double>(),n["distance_range_m"][1].as<double>()};
    if(!std::isfinite(range[0]) || !std::isfinite(range[1]) || range[0]<=0 || range[0]>=range[1]) {throw std::runtime_error("survey_distance_range_invalid");}
    c.distance_range=range;
  }
  return c;
}
void TaskManagerNode::setup_survey()
{
  survey_cancel_=create_client<action_msgs::srv::CancelGoal>("/k1muse/task/survey/_action/cancel_goal");
  survey_server_=rclcpp_action::create_server<Survey>(this,"/k1muse/task/survey",
    [this](const auto & id,std::shared_ptr<const Survey::Goal> g){return admit_survey(id,*g);},
    [this](std::shared_ptr<SurveyHandle> h) {
      if(!active_ || active_->survey!=h) {return rclcpp_action::CancelResponse::REJECT;}
      request_cancel();return rclcpp_action::CancelResponse::ACCEPT;
    },[this](std::shared_ptr<SurveyHandle> h) {
      active_=std::move(prepared_goal_);active_->survey=h;inference_->business(true);advance_survey();
    });
}
bool TaskManagerNode::ready_pose_ok() const
{
  if(!arm_status_) {return false;}
  if(arm_status_->extended) {
    return !arm_status_->is_busy && !arm_status_->has_fault && !arm_status_->active_source &&
      arm_status_->posture==ArmStatus::POSTURE_CARRY;
  }
  for(const auto * p:{&config_.front,&config_.top}) {
    const auto it=p->poses.find("ready");
    if((p->calibrated || survey_config_.enabled) && it!=p->poses.end()) {
      const auto & v=it->second;
      if(std::hypot(std::hypot(arm_status_->current_x-v[0],arm_status_->current_y-v[1]),arm_status_->current_z-v[2])<=.010) {return true;}
    }
  }
  return false;
}
const SurveyLayer & TaskManagerNode::survey_layer(const SurveyRun & run) const
{return survey_layers_[run.layer_indices[run.index]];}
std::string TaskManagerNode::survey_admission_error(
  const std::string & drug, std::vector<size_t> * selected) const
{
  if(!survey_error_.empty()) {return survey_error_;}
  if(!survey_config_.enabled) {return "survey_disabled";}
  const auto error=warehouse_context_error();if(!error.empty()) {return error;}
  if(active_ || recovery_pending_) {return "task_busy";}
  if(motion_inhibited_) {return "motion_inhibited";}
  if(holding_!=Holding::Empty) {return "holding_not_empty";}
  if(!hardware_ready_for_task() || !stopped()) {return "motion_preparation_required";}
  if(!nav_->action_server_is_ready() || !gate_->service_is_ready() || !arm_client_->action_server_is_ready() || !lift_client_->action_server_is_ready()) {return "survey_backend_unavailable";}
  if(survey_config_.distance_range && ((*survey_config_.distance_range)[0]>config_.observation_distance ||
    (*survey_config_.distance_range)[1]<config_.observation_distance)) {return "survey_distance_range_excludes_observation_distance";}
  bool matched=false,scannable=false;
  for(size_t i=0;i<survey_layers_.size();++i) {
    const auto & layer=survey_layers_[i];
    if(!drug.empty() && layer.drug!=drug) {continue;}
    matched=true;scannable=scannable || layer.scannable();
    if(selected) {selected->push_back(i);}
  }
  if(!drug.empty() && !matched) {return "survey_drug_not_found";}
  if(!scannable) {return "no_scannable_layers";}
  return "";
}
rclcpp_action::GoalResponse TaskManagerNode::admit_survey(const rclcpp_action::GoalUUID & id,const Survey::Goal & goal)
{
  prepared_goal_.reset();
  try {
    auto t=std::make_shared<Active>();t->kind=TaskKind::Survey;t->survey_run=std::make_unique<SurveyRun>();
    auto & run=*t->survey_run;run.drug_name=goal.drug_name;
    const auto error=survey_admission_error(goal.drug_name,&run.layer_indices);
    if(!error.empty()) {throw std::runtime_error(error);}
    if(!goal.map_id.empty() && goal.map_id!=map_) {throw std::runtime_error("map_changed");}
    t->id=rclcpp_action::to_string(id);t->context=context_;
    Task::Goal back;back.task_name=config_.return_point;t->return_pose=resolve(back);
    for(const auto i:run.layer_indices) {
      const auto & l=survey_layers_[i];
      run.results.push_back({{"shelf_id",l.shelf_id},{"layer",l.layer},{"drug",l.drug},
        {"status",l.drug.empty()?"skipped":"not_visited"},{"attempts",0},{"quantity",nullptr},{"reason",""}});
    }
    prepared_goal_=std::move(t);return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  } catch(const std::exception & e) {
    last_survey_rejection_={{"goal_id",rclcpp_action::to_string(id)},{"reason",e.what()}};
    RCLCPP_WARN(get_logger(),"Survey rejected: %s",e.what());return rclcpp_action::GoalResponse::REJECT;
  }
}
void TaskManagerNode::enter_survey(SurveyPhase phase)
{
  auto & s=*active_->survey_run;
  if(phase!=s.phase && (phase==SurveyPhase::LocateStart || phase==SurveyPhase::SettleEnd)) {s.qr_started=Clock::now();}
  s.phase=phase;s.phase_started=Clock::now();
  active_->waiting_permit=false;survey_feedback();
}
Json TaskManagerNode::survey_state() const
{
  Json r={{"enabled",survey_config_.enabled},{"config_error",survey_error_},{"admission_error",survey_admission_error()},
    {"last_survey_rejection",last_survey_rejection_},{"last_result",last_survey_result_}};
  if(active_ && active_->is_survey()) {
    const auto & s=*active_->survey_run;r["drug_name"]=s.drug_name;r["current"]=s.feedback;r["error"]=active_->error;r["blocked"]=active_->blocked;
    r["source_ns"]=s.last_boxes;r["qr_source_ns"]=s.last_qr;r["layer_error"]=s.layer_error;r["count_error"]=s.count_error;
  }
  return r;
}
void TaskManagerNode::survey_feedback()
{
  if(!active_ || !active_->is_survey()) {return;}
  auto t=active_;auto & s=*t->survey_run;
  static constexpr const char * stages[]={"prepare","next_layer","to_shelf","lift","locate_start","observe_start","sweep","settle_end","finalize_layer","recovery","return","finish"};
  static_assert(std::size(stages)==static_cast<size_t>(SurveyPhase::Finish)+1);
  const bool current=s.index<s.layer_indices.size() && s.phase!=SurveyPhase::Return && s.phase!=SurveyPhase::Finish;
  const auto * l=current?&survey_layer(s):nullptr;
  const int count=s.observing?s.counter.provisional_count():-1;
  if(s.feedback_phase==int(s.phase) && s.feedback_count==count && s.feedback_index==s.index && s.feedback_attempt==s.attempt) {return;}
  s.feedback_phase=int(s.phase);s.feedback_count=count;s.feedback_index=s.index;s.feedback_attempt=s.attempt;
  const Json feedback={{"stage",stages[static_cast<size_t>(s.phase)]},{"shelf_id",l?l->shelf_id:""},
    {"layer",l?l->layer:0},{"direction",l?(s.left_to_right?"left_to_right":"right_to_left"):"none"},
    {"attempt",l?s.attempt:0},{"provisional_count",count}};
  if(feedback==s.feedback) {return;}s.feedback=feedback;
  if(!t->survey || !t->survey->is_active()) {return;}
  auto f=std::make_shared<Survey::Feedback>();f->stage=feedback.at("stage");f->shelf_id=feedback.at("shelf_id");
  f->layer=feedback.at("layer");f->direction=feedback.at("direction");f->attempt=feedback.at("attempt");f->provisional_count=feedback.at("provisional_count");
  t->survey->publish_feedback(f);
}
void TaskManagerNode::settle_survey(SurveyPhase next)
{
  auto t=active_;t->survey_run->next=next;
  web_call("wait_stopped",Json::object(),[this,t] {
    if(!hardware_ok()) {fail("survey hardware not idle after positioning");return;}
    enter_survey(t->survey_run->next);advance_survey();
  });
}
void TaskManagerNode::advance_survey()
{
  if(operator_recovery_) {advance_operator_recovery();return;}
  auto t=active_;if(!t || !t->is_survey() || wake_step_!=WakeStep::None || t->pending!=Pending::None || t->nav_active || t->blocked || t->upper_cancel_pending) {return;}
  auto & s=*t->survey_run;
  if(t->cancel || !t->error.empty()) {finish_survey();return;}
  if(!s.layer_error.empty() && s.phase!=SurveyPhase::Recovery) {enter_survey(SurveyPhase::Recovery);}
  switch(s.phase) {
    case SurveyPhase::Prepare:
      if(!t->business_reserved) {
        web_call("set_business",{{"state","starting"}},[this,t] {
          t->business_reserved=true;advance_survey();
        });
      } else if(prepare_business_arm()) {
        enter_survey(SurveyPhase::NextLayer);advance_survey();
      }
      break;
    case SurveyPhase::NextLayer: {
      while(s.index<s.layer_indices.size() && !survey_layer(s).scannable()) {
        const auto & l=survey_layer(s);auto & result=s.results[s.index];
        if(!l.drug.empty()) {
          result["status"]="incomplete";result["reason"]=l.unavailable_reasons.empty()?"unavailable":l.unavailable_reasons.front();
          inventory_.record_incomplete_layer(l.shelf_id,l.layer,l.drug,result.at("reason"));
        }
        ++s.index;
      }
      if(s.index==s.layer_indices.size()) {
        stop_vision([this,t] {auto & run=*t->survey_run;run.observing=false;
          enter_survey(SurveyPhase::Return);run.next=SurveyPhase::Finish;begin_navigation(t->return_pose,Phase::Finish);});return;
      }
      const auto & l=survey_layer(s);const bool new_shelf=l.shelf_id!=s.shelf;
      const bool navigate=new_shelf || !s.end_aligned;
      if(new_shelf) {s.entry_left=true;s.shelf=l.shelf_id;}
      s.left_to_right=s.entry_left;s.attempt=1;s.initialized=false;s.observing=false;
      s.ocr_seen.clear();
      s.end_aligned=s.edge_adjusted=false;s.layer_error.clear();s.count_error.clear();s.sweep_started={};
      s.work_distance=config_.observation_distance;s.sweep_speed=survey_config_.sweep_speed.value_or(config_.speed);s.results[s.index]["attempts"]=1;
      t->qr_moves=0;t->qr_travel=0;t->qr_point_stamp=0;
      if(navigate) {
        stop_vision([this,t] {auto & run=*t->survey_run;const auto & layer=survey_layer(run);
          enter_survey(SurveyPhase::ToShelf);run.next=SurveyPhase::Lift;
          begin_navigation(pose(run.entry_left?*layer.left_pose:*layer.right_pose),Phase::Lift);});
      } else {enter_survey(SurveyPhase::Lift);advance_survey();}
      break;
    }
    case SurveyPhase::Lift: {
      const auto z=*survey_layer(s).lift_z_m;s.next=SurveyPhase::LocateStart;
      if(std::abs(lift_status_->current_z-z)>.002) {send_lift(z,Phase::Scan);}
      else {settle_survey(SurveyPhase::LocateStart);}break;
    }
    case SurveyPhase::LocateStart:
      start_survey_vision();break;
    case SurveyPhase::ObserveStart: {
      // The entry coordinate, not a marker crossing, determines whether an
      // outside observation step is needed for boxes immediately at the edge.
      const double direction=s.left_to_right?1:-1;
      if(!s.edge_adjusted && survey_config_.edge_adjust>config_.position_tolerance &&
        (!s.entry_observed || *s.entry_observed>direction*s.sweep_origin)) {
        s.edge_adjusted=true;s.next=SurveyPhase::ObserveStart;
        const SurveyRun::PoseSample current{stamp(odom_->header),odom_->pose.pose.position.x,
          odom_->pose.pose.position.y,yaw_of(odom_->pose.pose.orientation)};
        const double d=s.sweep_origin-direction*survey_config_.edge_adjust-survey_camera_position(current);
        start_local(d*t->right_x,d*t->right_y,Phase::Scan,0,LocalPurpose::Qr);break;
      }
      enter_survey(SurveyPhase::Sweep);s.sweep_started=Clock::now();s.next=SurveyPhase::SettleEnd;
      t->qr_moves=0;t->qr_travel=0;open_local(LocalPurpose::SurveySweep);break;
    }
    case SurveyPhase::SettleEnd:
      // The same QR depth callback now aligns the terminal side, without clearing count evidence.
      break;
    case SurveyPhase::Finalize:
      finalize_survey_layer();break;
    case SurveyPhase::Recovery: {
      if(t->local_open) {stop_local();break;}
      // A lost coverage interval cannot be repaired by waiting at the end.
      clear_survey_depth();
      if(s.attempt<=survey_config_.max_rescans) {
        ++s.attempt;s.results[s.index]["attempts"]=s.attempt;
        s.ocr_seen.clear();
        s.recovery_reason=s.layer_error;s.layer_error.clear();s.count_error.clear();s.observing=false;
        s.initialized=s.end_aligned=s.edge_adjusted=false;
        s.sweep_speed=survey_config_.sweep_speed.value_or(config_.speed);
        if(s.recovery_reason=="field_of_view" && survey_config_.distance_range && survey_config_.distance_step>0 &&
          (*survey_config_.distance_range)[1]>config_.observation_distance+config_.position_tolerance) {
          s.work_distance=std::min((*survey_config_.distance_range)[1],config_.observation_distance+survey_config_.distance_step);
        }
        stop_vision([this,t] {
          auto & run=*t->survey_run;const auto & l=survey_layer(run);
          auto p=run.entry_left?*l.left_pose:*l.right_pose;const double d=run.work_distance-config_.observation_distance;
          p.x_m-=std::cos(p.yaw_rad)*d;p.y_m-=std::sin(p.yaw_rad)*d;
          t->qr_moves=0;t->qr_travel=0;t->qr_point_stamp=0;
          enter_survey(SurveyPhase::ToShelf);run.next=SurveyPhase::Lift;begin_navigation(pose(p),Phase::Lift);
        });break;
      }
      const auto & l=survey_layer(s);auto & result=s.results[s.index];
      const auto reason=s.sweep_started!=Clock::time_point{} && !s.count_error.empty()?s.count_error:s.layer_error;
      result["status"]="incomplete";result["reason"]=reason;
      inventory_.record_incomplete_layer(l.shelf_id,l.layer,l.drug,reason);
      if(s.end_aligned) {s.entry_left=!s.left_to_right;}
      s.observing=false;s.layer_error.clear();++s.index;
      enter_survey(SurveyPhase::NextLayer);advance_survey();break;
    }
    case SurveyPhase::Finish:finish_survey();break;
    default:break;
  }
}
void TaskManagerNode::survey_layer_failed(const std::string & reason)
{
  if(!active_ || !active_->is_survey()) {return;}auto t=active_;auto & s=*t->survey_run;
  if(s.layer_error.empty()) {
    s.layer_error=s.view_clipped && (reason=="qr_observation_timeout" || reason=="end_boundary_missing")?"field_of_view":reason;
    event("layer_failed",s.layer_error);
  }
  if(t->pending==Pending::Local) {stop_local();}
  else if(t->pending==Pending::None) {advance_survey();}
}
void TaskManagerNode::finalize_survey_layer()
{
  auto t=active_;auto & s=*t->survey_run;
  if(!s.end_aligned || !stopped()) {return;}
  if(!s.count_error.empty()) {survey_layer_failed(s.count_error);return;}
  if(s.last_boxes<=s.stop_source) {
    if(std::chrono::duration<double>(Clock::now()-s.phase_started).count()>config_.observation_timeout) {survey_layer_failed("boundary_observation_timeout");}
    return;
  }
  const auto result=s.counter.finalize();
  if(!result.complete) {
    survey_layer_failed(result.reason);return;
  }
  const auto & l=survey_layer(s);auto & row=s.results[s.index];row["status"]="complete";row["quantity"]=result.quantity;
  inventory_.commit_scan_layer(l.shelf_id,l.layer,l.drug,result.quantity);
  s.entry_left=!s.left_to_right;s.observing=false;++s.index;
  enter_survey(SurveyPhase::NextLayer);advance_survey();
}
void TaskManagerNode::finish_survey()
{
  auto t=active_;auto & s=*t->survey_run;
  if(t->pending!=Pending::None || t->nav_active || t->blocked || !gate_state_.empty()) {return;}
  if(t->local_open) {stop_local();return;}
  if(local_timer_) {local_timer_->cancel();local_timer_.reset();}
  cancel_deadline();
  if(t->cv_maybe || t->yolo_maybe || camera_info_sub_ || t->depth_mode != "off") {stop_vision([this]{finish_survey();});return;}
  if(!return_standby(t->error.empty() && !t->cancel && s.return_status=="succeeded" && !motion_inhibited_)) {return;}
  if(t->business_reserved && !t->resources_parked && ready_) {
    navigation_compute(t,false,true);return;
  }
  if(t->business_reserved) {web_call("set_business",{{"state","finished"},{"allow_motion",!motion_inhibited_}},[this,t] {
    t->business_reserved=false;finish_survey();});return;}
  if(s.observing && s.index<s.layer_indices.size() && s.results[s.index].at("status")=="not_visited") {
    const auto & l=survey_layer(s);s.results[s.index]["status"]="incomplete";
    s.results[s.index]["reason"]=t->cancel?"canceled":t->error;
    inventory_.record_incomplete_layer(l.shelf_id,l.layer,l.drug,s.results[s.index].at("reason"));
  }
  s.observing=false;
  const bool success=t->error.empty() && !t->cancel && s.return_status=="succeeded";
  bool complete=success && inventory_.persisted();
  for(const auto & row:s.results) {if(row.at("status")!="complete" && row.at("status")!="skipped") {complete=false;}}
  last_survey_result_={{"task_id",t->id},{"ocr",t->ocr},{"map_id",warehouse_.map_id},{"warehouse_revision",warehouse_.revision},{"drug_name",s.drug_name},
    {"completion",complete?"complete":"partial"},{"persisted",inventory_.persisted()},
    {"return_status",s.return_status},{"layers",s.results}};
  auto result=std::make_shared<Survey::Result>();result->message=success?(complete?"Inventory complete; returned to origin":"Inventory partial; returned to origin"):
    !t->error.empty()?t->error:"Inventory canceled";result->summary_json=last_survey_result_.dump();
  if(t->cancel && t->error.empty() && !t->survey->is_canceling()) {
    task_deadline_=create_wall_timer(std::chrono::milliseconds(1),[this,t]{cancel_deadline();if(active_==t) {finish_survey();}});return;
  }
  end_ocr(t);
  enter_survey(SurveyPhase::Finish);active_.reset();inference_->business(false);
  if(success) {t->survey->succeed(result);}else if(t->error.empty() && t->survey->is_canceling()) {t->survey->canceled(result);}else {t->survey->abort(result);}
}
}  // namespace k1muse_manager
