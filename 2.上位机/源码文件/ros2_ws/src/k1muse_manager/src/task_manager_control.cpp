#include "k1muse_manager/task_manager_node_impl.hpp"

namespace k1muse_manager
{
Json TaskManagerNode::inspect() const
{
  Json r = context_state();
  r["drug_catalog"]=drug_catalog_;
  r["ocr"]=ocr_state();
  r["holding"] = holding_ == Holding::Empty ? "empty" : holding_ == Holding::Confirmed ? "confirmed" : "unknown";
  const auto held=[](Holding h) {return h==Holding::Empty?"empty":h==Holding::Confirmed?"loaded":"unknown";};
  r["transport"]={{"left",held(left_holding_)},{"right",held(right_holding_)},{"hand",r["holding"]}};
  r["cargo_drugs"]={{"hand",cargo_drugs_[0]},{"right",cargo_drugs_[1]},{"left",cargo_drugs_[2]}};
  r["operator_recovery"]=operator_recovery_result_;
  r["recovery_pending"] = recovery_pending_; r["config_file"] = config_file_; r["fetch_enabled"] = config_.enabled;
  r["no_qr"] = config_.no_qr;
  r["delivery"]={{"enabled",config_.delivery.enabled},{"marker_id",config_.delivery.marker_id},
    {"point_name",config_.delivery.point_name},{"retreat_distance_m",config_.delivery.retreat_distance},
    {"marker_search_height_m",config_.delivery.search_height},
    {"configuration_error",delivery_configuration_error()}};
  r["wake_feedback"]={{"enabled",config_.wake_feedback.enabled},{"open_rad",config_.wake_feedback.open_rad},
    {"pending",wake_step_!=WakeStep::None},
    {"phase",wake_step_==WakeStep::Open?"opening":wake_step_==WakeStep::Close?"closing":"idle"},
    {"error",wake_error_}};
  if(active_) {
    if(active_->is_fetch) {r["fetch_items"]=fetch_items_state(*active_);r["current_drug"]=active_->drug;}
    r["delivery_status"]=delivery_status(*active_);
    r["delivered_quantity"]=active_->delivery_run?active_->delivery_run->delivered:0;
    if(active_->delivery_run) {
      const auto & d=*active_->delivery_run;
      r["delivery"]["targets"]=d.targets;r["delivery"]["alignment_elapsed_sec"]=d.elapsed;
      r["delivery"]["current_source"]=d.index<d.sources.size()?Json(DeliveryRun::names[d.sources[d.index]]):Json(nullptr);
    }
  }
  r["feedback"] = feedback_state();
  r["last_fetch_rejection"] = last_fetch_rejection_;
  r["warehouse"] = warehouse_state();
  const auto context_error=warehouse_context_error();
  const auto delivery_error=delivery_configuration_error();
  const bool executable=std::any_of(warehouse_.targets.begin(),warehouse_.targets.end(),[this](const auto & target){return target.executable() && target.fetch && target.fetch->grasp==config_.grasp_mode && (config_.no_qr || target.markers_available());});
  r["fetch_available"] = config_.enabled && config_.calibrated && context_error.empty() && delivery_error.empty() && executable;
  r["fetch_flow_error"] = !context_error.empty() ? context_error : !delivery_error.empty()?delivery_error:
    !config_.enabled ? "fetch_disabled" : !config_.calibrated ? "calibration_unconfirmed" : !executable ? "no_executable_warehouse_target" : "";
  r["fetch_admission"]=Json::object();
  bool fetch_ready=false;std::string blocked_reason=fetch_admission_error(nullptr);
  for(const auto & target:warehouse_.targets) {
    if(target.drug.empty() || r["fetch_admission"].contains(target.drug)) {continue;}
    const auto * selected=warehouse_.select(target.drug,!config_.no_qr,config_.grasp_mode);
    const auto error=fetch_admission_error(selected);
    r["fetch_admission"][target.drug]={{"ready",error.empty()},{"reason",error}};
    fetch_ready=fetch_ready || error.empty();
    if(!error.empty()) {blocked_reason=error;}
  }
  r["fetch_ready"]=fetch_ready;r["fetch_blocked_reason"]=fetch_ready?"":blocked_reason;
  if(restock_config_.error.empty() && restock_config_.placement_test) {
    const auto & p=*restock_config_.placement_test->geometry->left_pose;
    r["restock_test_pose"]={{"x",p.x_m},{"y",p.y_m},{"yaw",p.yaw_rad}};
  }
  r["last_result"] = last_result_;
  if(active_ && active_->restock) {r["restock"]=restock_status(*active_);}
  else if(!active_ && last_result_.contains("restock")) {r["restock"]=last_result_.at("restock");}
  if(active_ && !active_->prescription_order.empty()) {
    r["prescription"]={{"order_no",active_->prescription_order},{"task_id",active_->id},
      {"status","claiming"},{"phase",phase_name(active_->phase)},
      {"delivered_quantity",active_->delivery_run?active_->delivery_run->delivered:0}};
  } else if(!active_ && last_result_.contains("prescription")) {
    r["prescription"]=last_result_.at("prescription");
  }
  r["survey"]=survey_state();
  r["navigation"]=active_?navigation_diagnostics(*active_):last_navigation_;
  if (active_ && (active_->is_fetch || active_->kind==TaskKind::Delivery)) {
    const auto & t = *active_;
    if(t.is_fetch) {r["requested_quantity"]=t.requested_quantity;r["planned_quantity"]=t.planned_quantity;r["fetched_quantity"]=t.fetched_quantity;}
    r["phase"] = phase_name(t.phase); r["step_id"] = t.step_id;
    const char * pending_names[]={"none","service","navigation","arm_ready","arm","lift","arm_status","lift_status","local"};
    r["pending"] = pending_names[static_cast<size_t>(t.pending)]; r["cancel_requested"] = t.cancel;
    r["pause_requested"] = t.pause_requested; r["blocked"] = t.blocked; r["error"] = t.error;
    r["shelf_id"] = t.target.shelf_id; r["layer"] = t.target.layer; r["drug"] = t.drug; r["search_offset_m"] = t.search_offset;
    r["search_ready"]=t.search_ready;r["left_confirmed"]=t.left_confirmed;r["right_reached"]=t.right_reached;
    r["qr_context_error"]=t.qr_context_error;
    r["cv_source_ns"]=t.cv_frame_stamp;r["boundary_wait"]=t.boundary_wait;
    r["left_marker_q"]=t.left_marker.stamp ? Json(t.left_marker.q) : Json(nullptr);
    r["right_marker_q"]=t.right_marker.stamp ? Json(t.right_marker.q) : Json(nullptr);
    r["right_limit_m"]=t.right_limit_m;r["search_start_offset_m"]=t.search_start_offset;
    r["shelf_reference_odom"]={t.shelf_odom_x,t.shelf_odom_y};
    r["candidate_q"]=t.candidate.valid ? Json(t.candidate.q) : Json(nullptr);
    r["candidate_source_ns"]=t.candidate.stamp;r["point_barrier_ns"]=t.barrier;
    r["shelf_inward_odom"]={t.inward_x,t.inward_y};r["shelf_right_odom"]={t.right_x,t.right_y};
    r["yaw_hold_rad"]=t.shelf_yaw;r["camera_right_sign"]=t.camera_right_sign;
    r["waiting_point"]=t.waiting_point;r["reacquisitions"]=t.reacquisitions;
    r["locked_id"]=t.locked_id;r["tracking_lost"]=t.tracking_lost;
    r["vision"]=vision_diagnostics(t);r["failure_snapshot"]=t.failure_snapshot;r["hardware_result"]=t.hardware_diag;
    r["target_lost_sec"]=t.tracking_lost?std::chrono::duration<double>(Clock::now()-t.lost_since).count():0.0;
    r["scan_elapsed_sec"]=t.scan_elapsed;r["search_elapsed_sec"]=t.search_elapsed;r["framing_elapsed_sec"]=t.framing_elapsed;
    r["grasp"]=config_.grasp_mode;r["loaded_revision"]=warehouse_.revision;
    r["tcp"] = t.plan.tcp; r["approach"] = t.plan.approach; r["target_stamp_ns"] = t.target_stamp;
    r["camera_forward_depth_m"]=t.camera_distance?Json(*t.camera_distance):Json(nullptr);
    r["camera_right_offset_m"]=t.camera_lateral?Json(*t.camera_lateral):Json(nullptr);
    r["approach_steps"]=t.approach_steps;r["approach_inward_m"]=t.inward_offset;
    r["initial_shelf_clearance_m"]=t.initial_shelf_clearance;r["approach_limit_m"]=t.approach_limit;
    r["surface_arm_base"]=t.target_stamp?Json(t.surface):Json(nullptr);
  }
  return r;
}
void TaskManagerNode::task_control(const Control::Request & req, Control::Response & res)
{
  const auto a = Json::parse(req.arguments.empty() ? "{}" : req.arguments);
  if(req.operation=="start_restock") {
    if(!a.is_object() || !a.empty()) {throw std::runtime_error("restock expects empty arguments");}
    res.result=Json{{"task_id",start_restock()}}.dump();return;
  }
  if(req.operation=="start_restock_placement") {
    const auto shelf=a.at("shelf_id").get<std::string>();
    const auto layer=a.at("layer").get<int>();
    const auto & layers=restock_config_.layers;
    const auto selected=std::find_if(layers.begin(),layers.end(),[&](const auto & row) {
      return row.target->shelf_id==shelf && row.target->layer==layer;
    });
    if(selected==layers.end()) {throw std::runtime_error("placement test requires a calibrated restock layer");}
    const auto & drug=selected->target->drug;
    if(a.at("left_drug")!=drug || a.at("right_drug")!=drug) {
      throw std::runtime_error("both trays must contain the selected layer's drug");
    }
    res.result=Json{{"task_id",start_restock(&*selected)}}.dump();return;
  }
  if(req.operation=="prescription_record" || req.operation=="prescription_claim" ||
     req.operation=="prescription_list" || req.operation=="prescription_clear_delivered" ||
     req.operation=="prescription_clear_all" || req.operation=="prescription_mark_picked") {
    res.result=prescription_control(req.operation,a).dump();
    return;
  }
  if(active_ && (active_->is_survey() || active_->restock) && (req.operation=="pause" || req.operation=="next" ||
    req.operation=="continue" || req.operation=="breakpoints")) {
    throw std::runtime_error(active_->is_survey()?"unsupported_for_survey":"unsupported_for_restock");
  }
  if(req.operation=="inventory_get" || req.operation=="inventory_set") {
    if(!warehouse_loaded_ || a.at("map_id")!=warehouse_.map_id) {throw std::runtime_error("map_changed");}
    if(req.operation=="inventory_get") {res.result=inventory_.inventory_state(warehouse_).dump();return;}
    if(active_ || prepared_goal_) {throw std::runtime_error("business_busy");}
    const auto & q=a.at("quantity");
    if(!q.is_number_integer() || q.get<double>()<0 || q.get<double>()>INT32_MAX) {throw std::runtime_error("quantity_invalid");}
    const auto it=std::find_if(warehouse_.targets.begin(),warehouse_.targets.end(),[&](const auto & t) {
      return t.shelf_id==a.at("shelf_id") && t.layer==a.at("layer");
    });
    if(it==warehouse_.targets.end()) {throw std::runtime_error("layer_not_found");}
    if(it->drug.empty() || it->drug!=a.at("drug")) {throw std::runtime_error("drug_changed");}
    res.result=inventory_.set_inventory_quantity(it->shelf_id,it->layer,it->drug,q.get<int>()).dump();return;
  }
  if (req.operation == "inspect") {}
  else if(req.operation=="recover_lower" || req.operation=="recover_upper") {
    start_operator_recovery(req.operation=="recover_lower",req.request_id);
    res.result=operator_recovery_result_.dump();return;
  }
  else if(req.operation=="start_delivery") {start_delivery_task();}
  else if (req.operation == "preview") {
    Json r = inspect(); r["pick"] = Json::array(); r["exit"] = Json::array();
    const auto & grasp=config_.grasp_mode;
    if(a.contains("drug_name")) {
      const auto * target=warehouse_.select(a.at("drug_name").get<std::string>(), !config_.no_qr, config_.grasp_mode);
      if(!target) {
        const auto name=a.at("drug_name").get<std::string>();
        const auto found=std::find_if(warehouse_.targets.begin(),warehouse_.targets.end(),[&](const auto & v){return v.drug==name;});
        if(found!=warehouse_.targets.end()) {target=&*found;}
      }
      if(!target) {throw std::runtime_error("no warehouse drug target");}
      r["selected_shelf_id"]=target->shelf_id;r["selected_layer"]=target->layer;r["selected_target_available"]=target->executable() && target->fetch && target->fetch->grasp==config_.grasp_mode && (config_.no_qr || target->markers_available());
    }
    const auto & p = grasp == "front" ? config_.front : config_.top; r["grasp"] = grasp;
    for (const auto & step : p.pick) {r["pick"].push_back({{"id",step.id},{"target",step.target},{"kind",int(step.kind)}});}
    for (const auto & step : p.exit) {r["exit"].push_back({{"id",step.id},{"target",step.target},{"kind",int(step.kind)}});}
    {
      const auto quantity=a.value("quantity",1);
      if(quantity<1 || quantity>3) {throw std::runtime_error("quantity_invalid");}
      const int planned=quantity;
      r["requested_quantity"]=quantity;r["planned_quantity"]=planned;
      r["placement"]=Json::array();
      for(int i=0;i<planned;++i) {r["placement"].push_back({{"destination",i==planned-1?"hand":i==0?"left":"right"},
        {"command",grasp=="top"?Json(i==planned-1?ArmGoal::TOP_PICK_HOLD:i==0?ArmGoal::TOP_PICK_PLACE_LEFT:ArmGoal::TOP_PICK_PLACE_RIGHT):
          Json(i==planned-1?ArmGoal::FRONT_PICK_HOLD:i==0?ArmGoal::FRONT_PICK_PLACE_LEFT:ArmGoal::FRONT_PICK_PLACE_RIGHT)}});}
    }
    r["grasp_profiles"]=Json::object();
    for(const auto name:{"front","top"}) {
      const auto & summary=std::string(name)=="front" ? config_.front : config_.top;
      Json pick=Json::array(),exit=Json::array();
      for(const auto & step:summary.pick) {pick.push_back({{"id",step.id},{"target",step.target},{"kind",int(step.kind)}});}
      for(const auto & step:summary.exit) {exit.push_back({{"id",step.id},{"target",step.target},{"kind",int(step.kind)}});}
      r["grasp_profiles"][name]={{"calibrated",summary.calibrated},{"pick",pick},{"exit",exit}};
    }
    r["warehouse_targets"] = Json::array();
    for (const auto & target : warehouse_.targets) {
      Json row = {{"shelf_id", target.shelf_id}, {"layer", target.layer},
        {"drug", target.drug}, {"executable", target.executable()},
        {"unavailable_reasons", target.unavailable_reasons}, {"marker_reasons", target.marker_reasons}, {"grasp", target.fetch && target.fetch->grasp ? Json(*target.fetch->grasp) : Json(nullptr)}, {"initial_lift_z_m", nullptr}, {"observation_pose", nullptr}};
      if (target.initial_lift_z_m) {row["initial_lift_z_m"] = *target.initial_lift_z_m;}
      if (target.observation_pose) {
        const auto & pose = *target.observation_pose;
        row["observation_pose"] = {{"x_m", pose.x_m}, {"y_m", pose.y_m}, {"yaw_rad", pose.yaw_rad}};
      }
      r["warehouse_targets"].push_back(std::move(row));
    }
    res.result = r.dump(); return;
  } else if (req.operation == "reload") {
    if (active_ || motion_inhibited_ || holding_ != Holding::Empty || left_holding_!=Holding::Empty || right_holding_!=Holding::Empty) {throw std::runtime_error("reload requires confirmed idle/empty hardware");}
    auto c = load_fetch_config(config_file_);
    reload_fetch_profiles(config_, c);
  } else if (req.operation == "confirm_empty") {
    if (active_ || recovery_pending_ || !a.value("confirmed", false) || !hardware_ok() || !stopped() ||
      (arm_status_->extended && arm_status_->holding!=ArmStatus::HOLDING_EMPTY) ||
      (motion_inhibited_ && !ready_pose_ok()))
    {throw std::runtime_error("operator confirmation and fresh idle hardware required; posture recovery requires ready pose");}
    if (!motion_inhibited_) {holding_ = left_holding_ = right_holding_ = Holding::Empty;cargo_drugs_={};}
    else {
      if (!gate_->service_is_ready()) {throw std::runtime_error("motion owner unavailable for recovery");}
      recovery_pending_ = true; const auto op = ++recovery_sequence_;
      auto request = std::make_shared<Control::Request>(); request->operation = "confirm_motion_ready";
      request->client_id = instance_; request->request_id = std::to_string(++gate_sequence_);
      request->arguments = Json{{"manager_instance",instance_},{"context_id",context_},{"sequence",gate_sequence_}}.dump();
      task_deadline_ = create_wall_timer(std::chrono::duration<double>(config_.service_timeout),[this,op] {
        if (op != recovery_sequence_) {return;} cancel_deadline(); recovery_pending_=false;
        ++recovery_sequence_; last_result_["recovery_error"]="motion recovery acknowledgement timeout";
      });
      gate_->async_send_request(request,[this,op](rclcpp::Client<Control>::SharedFuture f) {
        if (op != recovery_sequence_) {return;} cancel_deadline(); recovery_pending_=false;
        if (f.get()->accepted && hardware_ok() && stopped() && ready_pose_ok()) {
          holding_=left_holding_=right_holding_=Holding::Empty;cargo_drugs_={};motion_inhibited_=false;
        } else {last_result_["recovery_error"]="motion recovery rejected or hardware changed";}
      });
    }
  } else if (req.operation == "breakpoints") {
    std::set<std::string> next;
    for (const auto & v : a.at("steps")) {
      const auto s = v.get<std::string>();
      if (s.size() > 128 || (s.rfind("before:",0) && s.rfind("after:",0))) {throw std::runtime_error("expected before:step or after:step");}
      next.insert(s);
    }
    breakpoints_ = std::move(next);
  } else if (req.operation == "cancel") {cancel_current();}
  else if (req.operation == "pause" || req.operation == "next" || req.operation == "continue") {
    if (!active_ || (!active_->is_fetch && active_->kind!=TaskKind::Delivery) || active_->blocked || active_->cancel) {throw std::runtime_error("no controllable fetch task");}
    auto t = active_;
    if (req.operation == "pause") {
      update_budgets(); t->pause_requested = true;
      if(t->pending==Pending::ArmReady) {cancel_deadline();t->pending=Pending::None;}
      if (t->pending == Pending::Local) {stop_local();} else {advance_business();}
    } else {
      if (!t->pause_requested || t->pending != Pending::None || t->nav_active) {throw std::runtime_error("wait for the current operation to finish pausing");}
      if(req.operation=="next" && !t->paused_boundary.empty()) {throw std::runtime_error("stage breakpoints require continue; next advances one ARM step only");}
      if(t->paused_boundary.rfind("before:",0)==0) {t->boundary_skip=t->paused_boundary;}
      t->paused_boundary.clear();t->budget_tick=Clock::now();
      t->pause_requested = false; t->one_step = req.operation == "next";
      // A pause before contact invalidates the snapshot. Do not grip an old point.
      if (t->phase == Phase::Grasp && holding_ != Holding::Confirmed && !fresh(t->target_stamp, config_.observation_age)) {
        if (t->step_index == 0) {enter(t->search_ready ? Phase::Detect : Phase::Scan,"reobserve");}
        else {
          enter(Phase::Recover,"paused_target_recovery"); t->step_index = 0;
          ArmGoal open; open.command = ArmGoal::GRIPPER; open.target_rad = profile().open_rad;
          ArmGoal retreat = t->plan.pick.at(0).goal; retreat.command = ArmGoal::MOVE_POSE;
          retreat.x = t->plan.approach[0]; retreat.y = t->plan.approach[1]; retreat.z = t->plan.approach[2];
          retreat.roll = profile().roll; retreat.pitch = profile().pitch;
          ArmGoal ready = retreat; const auto & p = profile().poses.at("ready");
          ready.x=p[0]; ready.y=p[1]; ready.z=p[2]; ready.roll=p[3]; ready.pitch=p[4];
          t->recovery = {{"recovery_open",open},{"recovery_retreat",retreat},{"recovery_ready",ready}};
        }
      }
      // Clearing this step's breakpoint once permits stepping past it.
      if (!t->step_id.empty()) {t->skip_before=t->step_id;}
      advance();
    }
  } else {throw std::runtime_error("unknown task control operation");}
  res.result = inspect().dump();
}
}  // namespace k1muse_manager
