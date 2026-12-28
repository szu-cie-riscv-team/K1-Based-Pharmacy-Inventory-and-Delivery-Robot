#include "k1muse_manager/task_manager_node_impl.hpp"
#include <algorithm>
#include <tuple>

namespace k1muse_manager
{
void TaskManagerNode::setup_fetch()
{
  arm_stop_client_=create_client<Trigger>("/k1muse/arm/stop");
  arm_client_ = rclcpp_action::create_client<Arm>(this, "/k1muse/arm/command");
  lift_client_ = rclcpp_action::create_client<Lift>(this, "/k1muse/lift/command");
  yolo_ = create_client<Toggle>("/k1muse/perception/yolo/set_enabled");
  depth_control_ = create_client<Control>("/k1muse/perception/depth/control");
  fetch_cancel_ = create_client<action_msgs::srv::CancelGoal>("/k1muse/task/fetch_drug/_action/cancel_goal");
  arm_sub_ = create_subscription<ArmStatus>("/k1muse/arm/status", rclcpp::QoS(1).reliable(),
    [this](ArmStatus::ConstSharedPtr s) {
      const bool reset=arm_status_ && (arm_tick_after(arm_status_->tick_ms,s->tick_ms) ||
        s->extended!=arm_status_->extended ||
        (s->diag_code==ArmStatus::DIAG_HOME_REQUIRED && arm_status_->diag_code!=s->diag_code));
      arm_status_=s;
      if(reset) {
        holding_=Holding::Unknown;
        if(active_ && active_->business() && !operator_recovery_) {
          motion_inhibited_=true;
          fail("ARM restart or HOME required, check hand and trays",true);
          return;
        }
      }
      check_gripper_feedback();
      check_hardware();
    });
  chassis_sub_ = create_subscription<ChassisStatus>("/k1muse/chassis/status", rclcpp::QoS(1).reliable(),
    [this](ChassisStatus::ConstSharedPtr s) {chassis_status_ = s; finish_stop_feedback();});
  lift_sub_ = create_subscription<LiftStatus>("/k1muse/lift/status", rclcpp::QoS(1).reliable(),
    [this](LiftStatus::ConstSharedPtr s) {lift_status_ = s; check_gripper_feedback(); check_hardware();});
  odom_sub_ = create_subscription<Odom>("/odom", rclcpp::SensorDataQoS().keep_last(1),
    [this](Odom::ConstSharedPtr s) {on_odom(s);});
  local_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/k1muse/task/cmd_vel", rclcpp::QoS(1).reliable());
  fetch_server_ = rclcpp_action::create_server<Fetch>(this, "/k1muse/task/fetch_drug",
    [this](const auto & id, std::shared_ptr<const Fetch::Goal> g) {return admit_fetch(id, *g);},
    [this](std::shared_ptr<FetchHandle> h) {
      if (!active_ || active_->fetch != h) {return rclcpp_action::CancelResponse::REJECT;}
      request_cancel(); return rclcpp_action::CancelResponse::ACCEPT;
    }, [this](std::shared_ptr<FetchHandle> h) {
      auto task=std::move(prepared_goal_);
      task->fetch=h;
      start_fetch(std::move(task));
    });
  inference_->on_vision_failure([this](const std::string & error) {
    if(!active_ || !active_->business()) {return;}
    // The validated release confirms actual visual stop. Do not race a redundant
    // SetBool close against the provider's still-in-flight release ACK.
    auto t=active_;t->yolo_maybe=false;detections_sub_.reset();targets_sub_.reset();
    fail("vision failed: "+error); // Snapshot the last observations before cleanup.
    t->candidates.clear();t->targets.reset();t->candidate={};
  });
}
std::string TaskManagerNode::fetch_admission_error(const WarehouseTarget * target) const
{
  if(!config_error_.empty()) {return config_error_;}
  const auto context_error=warehouse_context_error();
  if(!context_error.empty()) {return context_error;}
  const auto delivery_error=delivery_configuration_error();
  if(!delivery_error.empty()) {return delivery_error;}
  if(!config_.enabled) {return "fetch_disabled";}
  if(!config_.calibrated) {return "calibration_unconfirmed";}
  if(active_) {return "task_busy";}
  if(recovery_pending_) {return "recovery_pending";}
  if(motion_inhibited_) {return "motion_inhibited";}
  if(holding_!=Holding::Empty) {return holding_==Holding::Confirmed?"holding_confirmed":"holding_unknown";}
  if(left_holding_!=Holding::Empty || right_holding_!=Holding::Empty) {return "transport_not_empty";}
  if(!hardware_ready_for_task()) {return "hardware_not_ready_or_stale";}
  if(arm_status_->extended && arm_status_->holding!=ArmStatus::HOLDING_EMPTY) {return "hand_not_empty";}
  if(arm_status_->extended && !config_.geometry.camera_rotation) {return "camera_rotation_missing";}
  if(!stopped()) {return "base_not_stopped";}
  if(!target || !target->executable() || (!config_.no_qr && !target->markers_available())) {return "no_executable_warehouse_target";}
  if(!nav_->action_server_is_ready() || !gate_->service_is_ready() || !arm_client_->action_server_is_ready() ||
    !lift_client_->action_server_is_ready()) {return "fetch_backend_unavailable";}
  return "";
}
std::shared_ptr<TaskManagerNode::Active> TaskManagerNode::prepare_fetch(
  const std::string & id,const Fetch::Goal & goal,const WarehouseTarget * & target)
{
  if(goal.items.empty()) {throw std::runtime_error("quantity_invalid");}
  auto t=std::make_shared<Active>();t->is_fetch=true;t->kind=TaskKind::Fetch;
  t->requested_quantity=0;
  for(const auto & request:goal.items) {
    if(request.quantity<1 || t->requested_quantity+request.quantity>(config_.delivery.enabled?255:3)) {
      throw std::runtime_error("quantity_invalid");
    }
    t->requested_quantity+=request.quantity;
    const auto same=std::find_if(t->fetch_lines.begin(),t->fetch_lines.end(),[&](const auto & line) {
      return line.result.drug_name==request.drug_name;
    });
    if(same!=t->fetch_lines.end()) {same->result.requested_quantity+=request.quantity;continue;}
    target=warehouse_.select(request.drug_name,!config_.no_qr,config_.grasp_mode);
    if(!target) {throw std::runtime_error("no_executable_warehouse_target: "+request.drug_name);}
    FetchLine line;line.target=*target;line.result.drug_name=target->drug;
    line.result.requested_quantity=request.quantity;t->fetch_lines.push_back(std::move(line));
  }
  // Shared preparation/hardware admission is checked once. All selected targets
  // have already passed select() for the same loaded grasp mode.
  const auto error=fetch_admission_error(&t->fetch_lines.front().target);
  if(!error.empty()) {throw std::runtime_error(error);}
  std::stable_sort(t->fetch_lines.begin(),t->fetch_lines.end(),[](const auto & a,const auto & b) {
    return std::tie(a.target.shelf_id,a.target.layer)<std::tie(b.target.shelf_id,b.target.layer);
  });
  t->planned_quantity=t->requested_quantity;
  for(auto & line:t->fetch_lines) {
    auto & r=line.result;r.planned_quantity=r.requested_quantity;
    RCLCPP_INFO(get_logger(),"Fetch %s shelf=%s/%d requested=%u planned=%u",r.drug_name.c_str(),
      line.target.shelf_id.c_str(),line.target.layer,r.requested_quantity,r.planned_quantity);
  }
  select_fetch_target(*t,0);
  t->id=id;t->context=context_;
  Task::Goal back;back.task_name=config_.return_point;t->return_pose=resolve(back);
  if(config_.delivery.enabled) {back.task_name=config_.delivery.point_name;t->delivery_pose=resolve(back);}
  return t;
}
void TaskManagerNode::start_fetch(std::shared_ptr<Active> task)
{
  active_=std::move(task);
  inference_->business(true);
  event("task_begin","drug="+active_->drug);
  advance_fetch();
}
rclcpp_action::GoalResponse TaskManagerNode::admit_fetch(const rclcpp_action::GoalUUID & id, const Fetch::Goal & goal)
{
  prepared_goal_.reset();
  const WarehouseTarget * target=nullptr;
  try {
    prepared_goal_=prepare_fetch(rclcpp_action::to_string(id),goal,target);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  } catch(const std::exception & e) {
    Json items=Json::array();
    for(const auto & item:goal.items) {items.push_back({{"drug",item.drug_name},{"quantity",item.quantity}});}
    last_fetch_rejection_={{"goal_id",rclcpp_action::to_string(id)},{"items",items},
      {"stamp_ns",now().nanoseconds()},{"reason",e.what()},{"busy",bool(active_)},
      {"shelf_id",target?Json(target->shelf_id):Json(nullptr)},{"layer",target?Json(target->layer):Json(nullptr)},
      {"recovery_pending",recovery_pending_},{"motion_inhibited",motion_inhibited_},
      {"holding",holding_==Holding::Empty?"empty":holding_==Holding::Confirmed?"confirmed":"unknown"},
      {"feedback",feedback_state()}};
    RCLCPP_WARN(get_logger(),"Fetch rejected: %s",last_fetch_rejection_.dump().c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
}

void TaskManagerNode::apply_fetch_inventory_delta()
{
  auto t=active_;if(!t || t->inventory_handled) {return;}t->inventory_handled=true;
  try {
    const auto r=inventory_.apply_fetch_inventory_delta(t->target);
    t->inventory_update={{"handled",true},{"quantity",r.at("quantity")},{"persisted",r.at("persisted")},{"error",r.at("error")}};
  }
  catch(const std::exception & e) {t->inventory_update={{"handled",true},{"quantity",nullptr},{"persisted",false},{"error",e.what()}};}
}
void TaskManagerNode::complete_fetch_item()
{
  auto t=active_;
  const auto cmd=t->arm_goal.command;
  const bool left=cmd==ArmGoal::TOP_PICK_PLACE_LEFT || cmd==ArmGoal::FRONT_PICK_PLACE_LEFT || cmd==ArmGoal::PLACE_LEFT;
  const bool right=cmd==ArmGoal::TOP_PICK_PLACE_RIGHT || cmd==ArmGoal::FRONT_PICK_PLACE_RIGHT || cmd==ArmGoal::PLACE_RIGHT;
  const size_t slot=left?2:right?1:0;
  holding_=slot?Holding::Empty:Holding::Confirmed;
  if(left) {left_holding_=Holding::Confirmed;}
  if(right) {right_holding_=Holding::Confirmed;}
  ++t->fetched_quantity;
  ++t->fetch_lines[t->fetch_index].result.fetched_quantity;
  cargo_drugs_[slot]=t->drug;
  t->inventory_handled=false;apply_fetch_inventory_delta();
  event("item_complete","requested="+std::to_string(t->requested_quantity)+" planned="+
    std::to_string(t->planned_quantity)+" fetched="+std::to_string(t->fetched_quantity));
  if(t->one_step || breakpoints_.count("after:"+t->step_id)) {t->one_step=false;t->pause_requested=true;}
  stage_boundary("after:grasp_complete");
  // Settle a physically completed item before honoring cancellation/pause.
  if(t->cancel || !t->error.empty()) {advance_fetch();return;}
  const auto & line=t->fetch_lines[t->fetch_index].result;
  if(t->onboard()==3 || line.fetched_quantity>=line.planned_quantity) {begin_fetch_return();return;}
  t->candidate={};t->last_candidate={};t->last_point=nullptr;t->locked_id.clear();t->tracking_lost=false;
  t->rejected_fetch_tracks.clear();
  t->candidates.clear();t->targets.reset();t->target_stamp=0;t->waiting_point=false;
  t->align_attempts=0;t->approach_steps=0;t->grip_attempts=0;t->grip_succeeded=false;t->framing_started=false;t->framing_elapsed=0;
  t->barrier=now().nanoseconds();t->step_index=0;t->inventory_handled=false;
  enter(Phase::Lift,"restore_observation_height");restore_arm_position(Phase::Lift);advance_fetch();
}
void TaskManagerNode::begin_fetch_return()
{
  auto t=active_;
  if(t->local_open) {t->next_phase=Phase::Withdraw;stop_local();return;}
  enter(Phase::Withdraw,"withdraw");restore_arm_position(Phase::Withdraw);advance_fetch();
}
void TaskManagerNode::advance_fetch()
{
  if(operator_recovery_) {advance_operator_recovery();return;}
  auto t=active_; if(!t || (!t->fetch && t->prescription_order.empty()) ||
    wake_step_!=WakeStep::None || t->nav_active || t->blocked || t->pending!=Pending::None || t->upper_cancel_pending) {return;}
  // A cancellation before tray placement still returns a completed, safely held box.
  if((t->cancel || !t->error.empty()) && t->phase==Phase::Exit && !t->inventory_handled &&
    t->hardware_result && holding_==Holding::Confirmed && !motion_inhibited_) {
    complete_fetch_item();return;
  }
  if(t->cancel || !t->error.empty()) {finish_fetch();return;}
  if(t->local_open) {stop_local();return;}
  if(t->pause_requested) {
    cancel_deadline();update_budgets();
    if(local_timer_) {local_timer_->cancel();local_timer_.reset();}
    if(t->cv_maybe || t->yolo_maybe || camera_info_sub_) {stop_vision([this,t] {
      if(t->phase==Phase::Detect || t->phase==Phase::Align || t->phase==Phase::Scan) {
        const bool waiting=t->phase==Phase::Align && t->waiting_point;
        const auto resumed=t->search_ready && (config_.no_qr || t->left_confirmed) ? (t->framing_started ? Phase::Align : Phase::Detect) : Phase::Scan;
        enter(resumed,"paused_observation");t->waiting_point=waiting && resumed==Phase::Align;
        t->candidate={};
      }
    });}
    return;
  }
  switch(t->phase) {
    case Phase::Prepare:
      if(!t->business_reserved) {
        web_call("set_business",{{"state","starting"}},[this,t] {
          t->business_reserved=true;advance_fetch();
        });
      } else if(prepare_business_arm()) {
        enter(Phase::ToShelf,"to_shelf");begin_navigation(t->pose,Phase::Lift);
      }
      break;
    case Phase::Lift:
      if(!hardware_ok() || !stopped()) {fail("hardware not ready after approach");break;}
      if(!odom_ || odom_->header.frame_id!="odom") {fail("expected odom frame");break;}
      {const auto next=t->search_ready && (config_.no_qr || t->left_confirmed)?Phase::Detect:Phase::Scan;
      if(std::abs(lift_status_->current_z-*t->target.initial_lift_z_m)>config_.position_tolerance) {send_lift(*t->target.initial_lift_z_m,next);}
      else {settle(next);}}break;
    case Phase::Scan: scan();break;
    case Phase::Detect: detect();break;
    case Phase::ArmAdjust: advance_arm_adjust();break;
    case Phase::Align: detect();break;
    case Phase::Grasp: case Phase::Exit: case Phase::Recover:
      advance_grasp();break;
    case Phase::Withdraw:
      if(t->cv_maybe || t->yolo_maybe || t->depth_mode!="off") {stop_vision([this] {advance_fetch();});break;}
      if(config_.withdraw>0) {start_local(-config_.withdraw*t->inward_x,-config_.withdraw*t->inward_y,Phase::NextTarget);}
      else {enter(Phase::NextTarget,"next_target");advance_fetch();}break;
    case Phase::NextTarget: {
      if(t->onboard()==3) {enter(Phase::Return,"return");advance_fetch();break;}
      auto & finished=t->fetch_lines[t->fetch_index].result;
      if(finished.fetched_quantity<finished.planned_quantity && finished.reason.empty()) {finished.reason="shelf_end";}
      const auto next=t->fetch_index+1;
      if(next==t->fetch_lines.size()) {enter(Phase::Return,"return");advance_fetch();break;}
      if(select_fetch_target(*t,next)) {enter(Phase::TargetEntry,"target_entry");advance_fetch();}
      else {enter(Phase::ToShelf,"to_shelf");begin_navigation(t->pose,Phase::Lift);}
      break;
    }
    case Phase::TargetEntry: {
      double dx=t->shelf_odom_x-odom_->pose.pose.position.x,dy=t->shelf_odom_y-odom_->pose.pose.position.y;
      const auto & q=odom_->pose.pose.orientation;
      const double turn=warehouse_wrap(t->shelf_yaw-2*std::atan2(q.z,q.w));
      const double distance=std::hypot(dx,dy);
      const double right=-dx*t->right_x-dy*t->right_y;
      const double inward=-dx*t->inward_x-dy*t->inward_y;
      const double tolerance=config_.position_tolerance;
      const bool in_search_band=config_.no_qr && !t->search_started && std::abs(inward)<=tolerance &&
        right>=*t->target.fetch->search_min_m-tolerance && right<*t->target.fetch->search_max_m-tolerance;
      if((distance<=tolerance || in_search_band) && std::abs(turn)<=config_.yaw_tolerance) {
        t->search_offset=right;t->search_start_offset=std::min(0.,right);t->inward_offset=inward;
        t->probe_next_layer=distance>tolerance && in_search_band;
        if(t->probe_next_layer) {event("same_shelf_observe","offset_m="+std::to_string(right));}
        enter(Phase::Lift,"next_layer_height");advance_fetch();break;
      }
      if(distance>.5) {dx*=.5/distance;dy*=.5/distance;}
      start_local(dx,dy,Phase::TargetEntry,turn);break;
    }
    case Phase::Return:
      if(t->onboard() && !prepare_business_arm(true)) {break;}
      if(config_.delivery.enabled && t->onboard()) {begin_delivery();}
      else {begin_navigation(t->return_pose,Phase::Finish);}break;
    case Phase::Finish: finish_fetch();break;
    default: break;
  }
}
void TaskManagerNode::finish_fetch()
{
  auto t=active_; if(!t || t->pending!=Pending::None || t->nav_active || t->blocked || !gate_state_.empty()) {return;}
  capture_failure();
  cancel_deadline();
  if(t->local_open) {stop_local();return;}
  if(local_timer_) {local_timer_->cancel();local_timer_.reset();}
  if(t->cv_maybe || t->yolo_maybe || t->depth_mode != "off") {stop_vision([this]{finish_fetch();});return;}
  camera_info_sub_.reset(); tf_listener_.reset(); tf_buffer_.reset();
  if(!return_standby(t->error.empty() && !t->cancel && t->phase==Phase::Finish && !motion_inhibited_)) {return;}
  if(t->business_reserved && !t->resources_parked && ready_) {
    navigation_compute(t,false,true);return;
  }
  if(t->business_reserved) {
    web_call("set_business",{{"state","finished"},{"allow_motion",!motion_inhibited_}},[this,t] {
      t->business_reserved=false;finish_fetch();
    });return;
  }
  const bool success=t->error.empty() && !t->cancel && t->phase==Phase::Finish && !motion_inhibited_;
  const std::string held=holding_==Holding::Confirmed?"confirmed":holding_==Holding::Empty?"empty":"unknown";
  auto result=std::make_shared<Fetch::Result>();
  result->requested_quantity=t->requested_quantity;result->planned_quantity=t->planned_quantity;result->fetched_quantity=t->fetched_quantity;
  result->delivered_quantity=t->delivered_quantity;
  for(const auto & line:t->fetch_lines) {result->items.push_back(line.result);}
  result->message=(success?"Returned: requested="+std::to_string(t->requested_quantity)+" planned="+std::to_string(t->planned_quantity)+" fetched="+std::to_string(t->fetched_quantity)+"; end="+(t->fetched_quantity>=t->planned_quantity?"planned_quantity_reached":"shelf_end"):
    !t->error.empty()?t->error:"Task canceled")+std::string("; holding=")+held+(motion_inhibited_?"; arm posture inhibits base motion":"");
  if(t->kind==TaskKind::Delivery && success) {result->message="Delivery returned";}
  result->message+="; delivered="+std::to_string(result->delivered_quantity)+"; delivery="+delivery_status(*t);
  event("task_end",result->message);
  Point3 requested;
  const bool has_target=t->target_stamp>0 && surface_to_tcp(t->surface,profile(),requested);
  last_result_={{"task_id",t->id},{"ocr",t->ocr},{"message",result->message},{"tcp",t->plan.tcp},{"approach",t->plan.approach},
    {"loaded_revision",warehouse_.revision},{"no_qr",config_.no_qr},{"scan_elapsed_sec",t->scan_elapsed},{"search_elapsed_sec",t->search_elapsed},
    {"left_confirmed",t->left_confirmed},{"right_reached",t->right_reached},{"reacquisitions",t->reacquisitions},
    {"locked_id",t->locked_id},{"tracking_lost",t->tracking_lost},
    {"search_offset_m",t->search_offset},{"framing_elapsed_sec",t->framing_elapsed},{"holding",held},
    {"candidate_valid",t->last_candidate.valid},{"candidate_q",t->last_candidate.valid?Json(t->last_candidate.q):Json(nullptr)},
    {"candidate_source_ns",t->last_candidate.stamp},
    {"candidate_age_sec",t->last_candidate.stamp?Json((now().nanoseconds()-t->last_candidate.stamp)*1e-9):Json(nullptr)},
    {"vision",vision_diagnostics(*t)},{"failure_snapshot",t->failure_snapshot},{"hardware_result",t->hardware_diag},
    {"navigation",last_navigation_},
    {"camera_right_sign",t->camera_right_sign},
    {"surface_arm_base",has_target?Json(t->surface):Json(nullptr)},{"requested_tcp",has_target?Json(requested):Json(nullptr)},
    {"camera_forward_depth_m",t->camera_distance?Json(*t->camera_distance):Json(nullptr)},
    {"camera_right_offset_m",t->camera_lateral?Json(*t->camera_lateral):Json(nullptr)},
    {"approach_steps",t->approach_steps},{"approach_inward_m",t->inward_offset},
    {"initial_shelf_clearance_m",t->initial_shelf_clearance},{"approach_limit_m",t->approach_limit},
    {"status",success?"succeeded":!t->error.empty()?"failed":"canceled"}};
  if(t->is_fetch && !t->inventory_handled && holding_!=Holding::Empty) {
    t->inventory_update={{"handled",false},{"quantity",nullptr},{"persisted",inventory_.persisted()},
      {"error","Exit not confirmed; review quantity by resurvey or manual correction"}};
  }
  last_result_["requested_quantity"]=t->requested_quantity;last_result_["planned_quantity"]=t->planned_quantity;
  last_result_["fetched_quantity"]=t->fetched_quantity;
  last_result_["delivered_quantity"]=result->delivered_quantity;last_result_["delivery_status"]=delivery_status(*t);
  const auto tray=[](Holding h) {return h==Holding::Empty?"empty":h==Holding::Confirmed?"loaded":"unknown";};
  last_result_["transport"]={{"left",tray(left_holding_)},{"right",tray(right_holding_)},{"hand",held}};
  last_result_["end_reason"]=t->fetched_quantity>=t->planned_quantity?"planned_quantity_reached":(success || t->right_reached || t->boundary_wait)?"shelf_end":"interrupted";
  last_result_["inventory_update"]=t->inventory_update;
  last_result_["items"]=fetch_items_state(*t);
  if(t->kind==TaskKind::Delivery) {
    for(const auto * key:{"requested_quantity","planned_quantity","fetched_quantity","end_reason","inventory_update"}) {last_result_.erase(key);}
    active_.reset();inference_->business(false);return;
  }
  if (t->fetch && t->cancel && t->error.empty() && !t->fetch->is_canceling()) {
    task_deadline_=create_wall_timer(std::chrono::milliseconds(1),[this,t] {
      cancel_deadline(); if(active_==t) {finish_fetch();}
    });return;
  }
  if(!t->prescription_order.empty()) {settle_prescription(*t);}
  end_ocr(t);
  active_.reset();inference_->business(false);
  if(!t->fetch) {return;}
  if(success) {t->fetch->succeed(result);}
  else if(t->error.empty() && t->fetch->is_canceling()) {t->fetch->canceled(result);}
  else {t->fetch->abort(result);}
}
}  // namespace k1muse_manager
