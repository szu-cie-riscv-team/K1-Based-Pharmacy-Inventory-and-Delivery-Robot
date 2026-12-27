#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace k1muse_manager
{

void TaskManagerNode::restock_pick()
{
  auto t=active_;auto & r=*t->restock;
  if(t->phase!=Phase::RestockPick || t->pending!=Pending::None || t->cancel || !t->error.empty()) {return;}
  const bool carrying=left_holding_!=Holding::Empty || right_holding_!=Holding::Empty || holding_!=Holding::Empty;
  const auto depart=[this,carrying]{
    cancel_deadline();enter(carrying?Phase::RestockSelect:Phase::Return,"restock_platform_done");advance_restock();
  };
  tf2::Transform view,arm;
  tf2::fromMsg(restock_view(),view);tf2::fromMsg(*r.optical_to_arm,arm);
  const auto arm_to_work=view*arm.inverse();
  const auto & area=restock_config_.area;
  const vision_msgs::msg::Detection3D * chosen=nullptr;double best=area[1];
  const auto & override_drug=restock_config_.drug_override;
  const std::string * chosen_drug=nullptr;
  const bool fresh_targets=r.targets && stamp(r.targets->header)>t->barrier &&
    fresh(stamp(r.targets->header),config_.observation_age);
  if(fresh_targets) {
    for(const auto & box:r.targets->detections) {
      if(box.id.empty() || box.results.empty()) {continue;}
      const auto & p=box.bbox.center.position;
      const auto point=arm_to_work*tf2::Vector3(p.x,p.y,p.z);
      if(point.x()<area[0] || point.x()>best || point.y()<area[2] || point.y()>area[3] ||
        point.z()<restock_config_.surface-restock_config_.depth_margin) {continue;}
      r.remaining="present";
      if(r.tried.count(box.id)) {continue;}
      if(override_drug.empty()) {
        const auto mapped=restock_config_.class_drug.find(box.results.front().hypothesis.class_id);
        if(mapped==restock_config_.class_drug.end()) {continue;}
        chosen_drug=&mapped->second;
      } else {chosen_drug=&override_drug;}
      best=point.x();chosen=&box;
    }
  }
  if(r.remaining=="empty" || holding_==Holding::Confirmed) {depart();return;}
  if(!chosen) {
    if(r.remaining=="unknown" && restock_config_.extra_view && !r.extra_view) {
      r.extra_view=true;cancel_deadline();
      const double dx=*restock_config_.extra_view-view.getOrigin().x();
      start_local(std::sin(r.yaw)*dx,-std::cos(r.yaw)*dx,Phase::RestockObserve,0,LocalPurpose::Qr);return;
    }
  }
  if(!chosen) {return;}
  const auto & position=chosen->bbox.center.position;
  const auto & grasp=profile();
  Point3 tcp;
  if(!surface_to_tcp({position.x,position.y,position.z},grasp,tcp)) {
    r.tried.insert(chosen->id);return;
  }
  const double lateral=(arm_to_work.getBasis()*tf2::Vector3(0,tcp[1],0)).x();
  if(std::abs(lateral)>config_.position_tolerance) {
    if(++t->align_attempts>config_.max_align) {fail("restock pick alignment exhausted");return;}
    start_local(std::sin(r.yaw)*lateral,-std::cos(r.yaw)*lateral,Phase::RestockPick,0,LocalPurpose::Qr);return;
  }
  t->arm_retried=false;t->adjust={};
  r.drug=*chosen_drug;
  r.confirm=RestockRun::Confirm{};
  r.confirm.target_id=chosen->id;
  r.confirm.expected_drug=r.drug;
  r.confirm.drug=r.drug;
  r.confirm.tcp=tcp;
  r.confirm.source=override_drug.empty()?"yolo_map":"override";
  event("restock_pick_selected","target="+chosen->id+" label="+
    chosen->results.front().hypothesis.class_id+" drug="+r.drug);
  if(enable_ocr_) {
    // OCR reads the printed drug name on the selected box before grasping.
    // YOLO provides the candidate; OCR confirms or corrects the drug identity.
    r.confirm.pending=true;
    r.confirm.diagnosis="running";
    ++r.ocr_attempt;
    observe_ocr({chosen->id});
    if(r.confirm.pending) {
      enter(Phase::RestockOcrConfirm,"restock_ocr_confirm");
      deadline(config_.observation_timeout,"restock OCR confirmation timeout");
      return;
    }
  }
  restock_plan_pick(tcp);
}

void TaskManagerNode::restock_plan_pick(const Point3 & tcp)
{
  auto t=active_;auto & r=*t->restock;
  r.drug=r.confirm.drug.empty()?r.confirm.expected_drug:r.confirm.drug;
  event("restock_confirm","target="+r.confirm.target_id+" expected="+r.confirm.expected_drug+
    " drug="+r.drug+" diagnosis="+r.confirm.diagnosis+" source="+r.confirm.source);
  r.slot=left_holding_==Holding::Empty?2:right_holding_==Holding::Empty?1:0;
  plan_pick(tcp,r.slot,true);
  t->transport_prepared=false;
  enter(Phase::Grasp,"restock_front_grasp");
  stop_vision([this]{advance_restock();});
}

void TaskManagerNode::restock_pick_timeout()
{
  auto t=active_;auto & r=*t->restock;
  const bool carrying=left_holding_==Holding::Confirmed || right_holding_==Holding::Confirmed;
  if(r.targets && stamp(r.targets->header)>t->barrier &&
    fresh(stamp(r.targets->header),config_.observation_age)) {
    event("restock_platform_no_target","observed_state="+r.remaining);
    r.remaining="no_target";
    enter(carrying?Phase::RestockSelect:Phase::Return,"restock_platform_done");advance_restock();
  } else if(carrying) {
    enter(Phase::RestockSelect,"restock_platform_review_after_batch");advance_restock();
  } else {fail("restock_platform_review");}
}

void TaskManagerNode::restock_confirm_timeout()
{
  auto t=active_;auto & r=*t->restock;
  if(t->phase!=Phase::RestockOcrConfirm || !r.confirm.pending) {return;}
  cancel_deadline();
  r.confirm.pending=false;
  r.confirm.diagnosis="timeout";
  r.confirm.drug=r.confirm.expected_drug;
  event("restock_ocr_confirm","target="+r.confirm.target_id+" diagnosis=timeout drug="+
    r.confirm.drug+" source="+r.confirm.source);
  restock_plan_pick(r.confirm.tcp);
}
}  // namespace k1muse_manager
