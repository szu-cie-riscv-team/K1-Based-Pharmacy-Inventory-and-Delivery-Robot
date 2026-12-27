#include <gtest/gtest.h>
#define K1MUSE_WEB_NO_MAIN
#include "../src/web_operator.cpp"
#include <filesystem>
#include <fstream>
#include <thread>
#include <cstdlib>

class WarehouseWebTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    const auto env = std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    std::string pattern = std::string(env ? env : "/tmp") + "/warehouse-web-XXXXXX";
    ASSERT_NE(::mkdtemp(pattern.data()), nullptr); dir = pattern;
    { std::ofstream file(dir + "/sample.pgm", std::ios::binary); file << "P5\n2 2\n255\n"; file.write("\0\377\120\252", 4); }
    { std::ofstream file(dir + "/sample.yaml"); file << "image: sample.pgm\nresolution: 0.05\norigin: [0,0,0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"; }
    web = std::make_shared<WebOperator>(); web->health_->cancel();
    web->maps_dir_ = dir; web->helper_ = K1MUSE_WEB_HELPER;
    peer = std::make_shared<rclcpp::Node>("warehouse_web_peer");
    client = peer->create_client<Request>("/k1muse/web/request");
    executor.add_node(web); executor.add_node(peer);
    ASSERT_TRUE(until([this] { return client->service_is_ready(); }));
    const auto claim = call("claim_control"); ASSERT_TRUE(claim.accepted);
    token = Json::parse(claim.result).at("token");
    ASSERT_TRUE(call("list_maps").accepted); ASSERT_TRUE(until([this] { return !web->busy(); }));
    ASSERT_EQ(web->known_maps_.size(), 1u); map = web->known_maps_[0].at("map_id");
    std::ifstream fixture(K1MUSE_WAREHOUSE_FIXTURE); document = Json::parse(fixture).at("document");
    document.erase("revision"); document["map_id"] = map; document["layout"]["anchor"] = nullptr;
  }
  void TearDown() override {
    executor.remove_node(web); executor.remove_node(peer);
    client.reset(); inspect_server.reset(); web.reset(); peer.reset(); std::filesystem::remove_all(dir);
  }
  bool until(const std::function<bool()> &condition) {
    const auto end = steady() + 3;
    while (steady() < end) { executor.spin_some(); if (condition()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
    return condition();
  }
  Request::Response call(const std::string &operation, Json args = Json::object(), const std::string &id = "") {
    auto request = std::make_shared<Request::Request>(); request->operation = operation;
    request->client_id = "warehouse-browser"; request->token = token;
    request->request_id = id.empty() ? std::to_string(++sequence) : id; request->arguments = args.dump();
    return send(request);
  }
  Request::Response send(const Request::Request::SharedPtr &request) {
    auto future = client->async_send_request(request);
    EXPECT_TRUE(until([&] { return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
    return *future.get();
  }
  Json completed() {
    EXPECT_TRUE(until([this] { return !web->busy(); }));
    const auto reply = call("get_operation", {{"operation_id", web->op_}});
    EXPECT_TRUE(reply.accepted); return Json::parse(reply.result);
  }
  void inspector() {
    inspect_server = peer->create_service<Request>("/k1muse/task/control",
      [this](Request::Request::SharedPtr request, Request::Response::SharedPtr response) {
        EXPECT_EQ(request->operation, "inspect"); ++inspect_calls; response->accepted = true;
        response->result = Json{{"manager_instance", "startup-instance"}, {"warehouse", {
          {"loaded_map_id", map}, {"loaded_revision", 1}, {"load_error", ""},
          {"capabilities", {{"geometry", {{"lift_zero_height_m", .222}}}}}}},
          {"fetch_available",true},{"fetch_ready",false},{"fetch_blocked_reason","holding_confirmed"},
          {"fetch_admission",{{"酒精",{{"ready",false},{"reason","holding_confirmed"}}}}}}.dump();
      });
    ASSERT_TRUE(until([this] { return web->warehouse_client_->service_is_ready(); }));
  }
  Json sync_args(unsigned revision = 0) { return {{"map_id", map}, {"base_revision", revision}, {"document", document}}; }
  std::string mode() const { return web->mode_; }
  bool no_active_map() const { return web->map_id_.empty(); }
  bool no_navigation_instance() const { return web->manager_instance_.empty(); }
  std::string heartbeat() { web->publish_state(true); return web->last_state_.operation_result; }
  bool buffers_cleared() const { return web->args_.empty() && web->file_.output.empty(); }
  void offline_inventory_round_trip() {
    ASSERT_TRUE(call("warehouse_sync",sync_args()).accepted);
    ASSERT_EQ(completed()["status"],"succeeded");
    const auto level=document["layout"]["shelves"][0]["levels"][0];
    const auto shelf=document["layout"]["shelves"][0]["id"];
    ASSERT_FALSE(level["drug"].get<std::string>().empty());
    ASSERT_TRUE(call("inventory_set",{{"map_id",map},{"shelf_id",shelf},
      {"layer",level["layer"]},{"drug",level["drug"]},{"quantity",6}}).accepted);
    const auto saved=completed();ASSERT_EQ(saved["status"],"succeeded");
    ASSERT_TRUE(saved["result"]["persisted"].get<bool>());
    const auto response=call("inventory_get",{{"map_id",map}});ASSERT_TRUE(response.accepted)<<response.error;
    const auto state=Json::parse(response.result);bool found=false;
    for(const auto & row:state["layers"]) if(row["shelf_id"]==shelf && row["layer"]==level["layer"]) {
      EXPECT_EQ(row["quantity"],6);found=true;
    }
    EXPECT_TRUE(found);EXPECT_EQ(mode(),"IDLE");EXPECT_TRUE(no_navigation_instance());
  }
  bool inspector_ready() const { return web->warehouse_client_->service_is_ready(); }
  void catalog_scene() {
    web->catalog_file_=dir+"/drug_catalog.yaml";
    web->catalog_default_=(std::filesystem::path(K1MUSE_WAREHOUSE_FIXTURE).parent_path().parent_path().parent_path()/"config/drug_catalog.default.yaml").string();
    web->known_maps_.clear();
  }
  void survey_slot(bool terminal=false) {
    web->op_="survey-op";web->request_id_="survey-request";web->op_name_="survey_warehouse";
    web->stage_=terminal?"":"survey_warehouse";
    web->result_={{"status",terminal?"succeeded":"running"},{"result",{{"completion","partial"},
      {"layers",Json::array({{{"large",std::string(40000,'x')}}})}}}};
  }
  bool original_survey_slot() const {return web->op_=="survey-op" && web->request_id_=="survey-request";}
  void invalid_survey_summary(const std::string & text) {
    using ServerGoal = rclcpp_action::ServerGoalHandle<SurveyWarehouse>;
    std::shared_ptr<ServerGoal> handle;
    auto server=rclcpp_action::create_server<SurveyWarehouse>(peer,"/k1muse/task/survey",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},
      [&](auto goal){handle=goal;});
    ASSERT_TRUE(until([&]{return web->survey_client_->action_server_is_ready();}));
    survey_slot();web->send_survey(map);
    ASSERT_TRUE(until([&]{return bool(handle);}));
    auto reply=std::make_shared<SurveyWarehouse::Result>();
    reply->message="physical survey succeeded";reply->summary_json=text;handle->succeed(reply);
    const auto state=completed();
    EXPECT_EQ(state["status"],"failed");
    EXPECT_EQ(state["result"]["message"],reply->message);
    EXPECT_EQ(state["result"]["action_status"],int(rclcpp_action::ResultCode::SUCCEEDED));
    EXPECT_NE(state["error"].get<std::string>().find("survey_summary_invalid"),std::string::npos);
  }
  bool inspecting() const { return web->stage_ == "warehouse_inspect"; }
  void timeout_inspector() { web->warehouse_deadline_ = steady() - .01; web->tick(); }
  void set_navigation_ready() { web->navigation_ready_ = true; }
  bool navigation_ready() const { return web->navigation_ready_; }
  void business(bool active) { web->business_ = active ? "external-task" : ""; }
  void age_session() { web->lease_ = steady() - 4; }
  void health() { web->health(); }
  bool session_retained() const { return web->token_ == token; }
  bool views_enabled() const { return web->telemetry_ || web->map_view_; }
  void stale_manual() { web->mode_ = "MANUAL"; web->input_.enable(steady() - 1); web->tick(); }
  bool manual_enabled() const { return web->input_.enabled; }
  Request::Response other_claim() {
    auto req = std::make_shared<Request::Request>(); req->client_id = "other-browser";
    req->request_id = "explicit-connect"; req->operation = "claim_control"; req->arguments = "{}";
    return send(req);
  }
  void reserve_context() { web->business_ = "fetch-unchanged"; web->navigation_context_ = "ctx-unchanged"; }
  bool same_context() const { return web->business_ == "fetch-unchanged" && web->navigation_context_ == "ctx-unchanged"; }
  void prepare_origin() {
    web->mode_ = "MAPPING"; web->stage_ = "prepare"; web->result_ = {{"status", "running"}};
    web->deadline_ = steady() + 5; web->prepare_mapping_origin();
  }
  bool origin_ready() const { return web->mapping_origin_ready_; }
  Json points() const { return web->points_; }
  bool has_origin_subscription() const { return bool(web->mapping_pose_sub_); }
  int helper_pid() const { return web->file_.pid; }
  std::string dir, map, token; unsigned sequence{0}, inspect_calls{0}; Json document;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<WebOperator> web; rclcpp::Node::SharedPtr peer;
  rclcpp::Client<Request>::SharedPtr client; rclcpp::Service<Request>::SharedPtr inspect_server;
};

TEST_F(WarehouseWebTest, PrescriptionRecordForwardsSavedCartWithoutStartingMotion) {
  const auto args=Json{{"order_no","0123"},{"phone_tail","0086"},
    {"items",Json::array({{{"drug_name","酒精"},{"quantity",2}}})}};
  unsigned calls=0;
  auto manager=peer->create_service<Request>("/k1muse/task/control",
    [&](Request::Request::SharedPtr request,Request::Response::SharedPtr response) {
      ++calls;
      EXPECT_EQ(request->operation,"prescription_record");
      EXPECT_EQ(Json::parse(request->arguments),args);
      response->accepted=true;
      response->result=R"({"order_no":"0123","status":"unclaimed"})";
    });
  ASSERT_TRUE(until([&] {return inspector_ready();}));
  ASSERT_TRUE(call("prescription_record",args,"prescription-save").accepted);
  const auto state=completed();
  EXPECT_EQ(state["result"]["order_no"],"0123");
  EXPECT_EQ(state["result"]["status"],"unclaimed");
  EXPECT_TRUE(call("prescription_record",args,"prescription-save").accepted);
  EXPECT_EQ(calls,1u);
  EXPECT_EQ(mode(),"IDLE");
}

TEST_F(WarehouseWebTest, PrescriptionHistoryForwardsListAndClearWithoutChangingMotionContext) {
  reserve_context();
  unsigned calls=0;
  auto manager=peer->create_service<Request>("/k1muse/task/control",
    [&](Request::Request::SharedPtr request,Request::Response::SharedPtr response) {
      ++calls;
      EXPECT_EQ(request->operation,calls==1?"prescription_list":"prescription_clear_delivered");
      response->accepted=true;
      response->result=calls==1?R"({"orders":[{"order_no":"0123","status":"delivered"}],"removed":0})":
        R"({"orders":[],"removed":1})";
    });
  ASSERT_TRUE(until([&] {return inspector_ready();}));
  ASSERT_TRUE(call("prescription_list",Json::object(),"prescription-list").accepted);
  EXPECT_EQ(completed()["result"]["orders"][0]["order_no"],"0123");
  ASSERT_TRUE(call("prescription_clear_delivered",Json::object(),"prescription-clear").accepted);
  EXPECT_EQ(completed()["result"]["removed"],1);
  EXPECT_EQ(calls,2u);
  EXPECT_TRUE(same_context());
}

TEST_F(WarehouseWebTest, MalformedSurveySummaryIsReportedInsteadOfEmptySuccess) {
  invalid_survey_summary("{invalid");
}
TEST_F(WarehouseWebTest, NonObjectSurveySummaryIsReportedInsteadOfEmptySuccess) {
  invalid_survey_summary("[]");
}
TEST_F(WarehouseWebTest, NullSurveySummaryIsReportedInsteadOfEmptySuccess) {
  invalid_survey_summary("null");
}

TEST_F(WarehouseWebTest, CatalogWorksWithoutMapManagerOrVoiceAndKeepsNamesOutOfHeartbeat) {
  catalog_scene();
  int commands=0;
  auto velocity=peer->create_subscription<Twist>("/cmd_vel",rclcpp::QoS(10),[&](Twist::ConstSharedPtr){++commands;});
  ASSERT_TRUE(call("drug_catalog_get").accepted);
  const auto initial=completed();ASSERT_EQ(initial["status"],"succeeded");
  EXPECT_TRUE(initial["result"]["drugs"].is_array());
  EXPECT_FALSE(std::filesystem::exists(dir+"/drug_catalog.yaml"));
  const Json rows={{{"name","新药甲"},{"aliases",{"甲药"}}}};
  ASSERT_TRUE(call("drug_catalog_save",{{"drugs",rows}},"save-catalog-once").accepted);
  EXPECT_EQ(completed()["result"]["drugs"],rows);
  EXPECT_EQ(mode(),"IDLE");EXPECT_TRUE(no_active_map());EXPECT_EQ(inspect_calls,0u);
  EXPECT_EQ(commands,0);EXPECT_TRUE(buffers_cleared());
  EXPECT_EQ(heartbeat().find("新药甲"),std::string::npos);
  const auto modified=std::filesystem::last_write_time(dir+"/drug_catalog.yaml");
  ASSERT_TRUE(call("drug_catalog_save",{{"drugs",Json::array()}},"save-catalog-once").accepted);
  EXPECT_EQ(std::filesystem::last_write_time(dir+"/drug_catalog.yaml"),modified);
  ASSERT_TRUE(call("drug_catalog_get").accepted);EXPECT_EQ(completed()["result"]["drugs"],rows);
  ASSERT_TRUE(call("drug_catalog_save",{{"drugs",Json::array()}}).accepted);
  EXPECT_TRUE(completed()["result"]["drugs"].empty());
}

TEST_F(WarehouseWebTest, SelectedMapCanBeReadOfflineWithoutChangingNavigationContext) {
  { std::ofstream file(dir + "/sample." + map.substr(0,12) + ".points.yaml");
    file << "map_id: " << map << "\ntasks:\n  Anchor: {x: 1, y: 2, yaw: 0}\n"; }
  ASSERT_TRUE(call("warehouse_get", {{"map_id", map}}).accepted);
  auto result = completed(); EXPECT_EQ(result["status"], "succeeded");
  EXPECT_TRUE(result["result"]["document"].is_null());
  EXPECT_EQ(result["result"]["synced_revision"], 0);
  EXPECT_TRUE(result["result"]["points"].contains("Anchor"));
  EXPECT_FALSE(result["result"].contains("manager"));
  EXPECT_EQ(mode(), "IDLE"); EXPECT_TRUE(no_active_map());
  EXPECT_FALSE(call("get_points", {{"map_id", map}}).accepted);
}
TEST_F(WarehouseWebTest, InventoryReadDoesNotReplaceRunningSurveyAndHeartbeatIsSmall) {
  inspect_server=peer->create_service<Request>("/k1muse/task/control",
    [this](Request::Request::SharedPtr request,Request::Response::SharedPtr response) {
      EXPECT_EQ(request->operation,"inventory_get");response->accepted=true;response->operation_id=request->request_id;
      response->result=Json{{"map_id",map},{"layers",Json::array({{{"quantity",0}}})}}.dump();
    });
  ASSERT_TRUE(until([this]{return inspector_ready();}));survey_slot();
  auto response=call("inventory_get",{{"map_id",map}});
  EXPECT_TRUE(response.accepted);EXPECT_TRUE(original_survey_slot());EXPECT_LT(heartbeat().size(),1000u);
  EXPECT_EQ(Json::parse(response.result)["layers"][0]["quantity"],0);
  survey_slot(true);EXPECT_LT(heartbeat().size(),1000u);
}
TEST_F(WarehouseWebTest, AdmissionStatusQueryDoesNotReadOrReplaceTheWarehouseDocument) {
  inspector();ASSERT_TRUE(call("warehouse_status").accepted);
  const auto value=completed();EXPECT_EQ(value["status"],"succeeded");
  EXPECT_TRUE(value["result"]["manager"]["fetch_available"].get<bool>());
  EXPECT_FALSE(value["result"]["manager"]["fetch_ready"].get<bool>());
  EXPECT_EQ(value["result"]["manager"]["fetch_admission"]["酒精"]["reason"],"holding_confirmed");
  EXPECT_FALSE(value["result"].contains("document"));EXPECT_LE(helper_pid(),0);
  EXPECT_TRUE(no_navigation_instance());EXPECT_EQ(inspect_calls,1u);
}

TEST_F(WarehouseWebTest, SyncOnlyPersistsAndFullResultNeverEntersHeartbeat) {
  inspector(); document["layout"]["shelves"][0]["name"] = std::string(45000, 'x');
  ASSERT_TRUE(call("warehouse_sync", sync_args()).accepted);
  EXPECT_EQ(completed()["result"]["synced_revision"], 1); EXPECT_EQ(inspect_calls, 0u);
  ASSERT_TRUE(call("warehouse_sync", sync_args(1)).accepted);
  EXPECT_EQ(completed()["result"]["synced_revision"], 2); EXPECT_EQ(inspect_calls, 0u);
  ASSERT_TRUE(call("warehouse_get", {{"map_id", map}}).accepted);
  const auto result = completed();
  EXPECT_EQ(result["result"]["document"]["layout"]["shelves"][0]["name"].get<std::string>().size(), 45000u);
  EXPECT_FALSE(result["result"].contains("manager"));
  EXPECT_EQ(result["result"]["synced_revision"], 2);
  EXPECT_EQ(inspect_calls, 0u); EXPECT_TRUE(no_navigation_instance());
  for (unsigned i = 0; i < 3; ++i) {
    const auto state = heartbeat(); const auto brief = Json::parse(state);
    EXPECT_LT(state.size(), 512u);
    EXPECT_FALSE(brief["result"].contains("document")); EXPECT_FALSE(brief["result"].contains("points"));
    EXPECT_FALSE(brief["result"].contains("manager"));
  }
  EXPECT_EQ(completed(), result); EXPECT_EQ(inspect_calls, 0u);
  EXPECT_TRUE(buffers_cleared());
}

TEST_F(WarehouseWebTest, DuplicateSyncIdDoesNotWriteAgainAndOldRevisionCannotOverwrite) {
  const auto first = call("warehouse_sync", sync_args(), "same-sync"); ASSERT_TRUE(first.accepted);
  const auto duplicate = call("warehouse_sync", sync_args(), "same-sync");
  EXPECT_TRUE(duplicate.accepted); EXPECT_EQ(first.operation_id, duplicate.operation_id);
  EXPECT_EQ(completed()["result"]["synced_revision"], 1);
  ASSERT_TRUE(call("warehouse_sync", sync_args()).accepted);
  const auto failed = completed(); EXPECT_EQ(failed["status"], "failed");
  EXPECT_EQ(failed["error"], "warehouse_revision_changed");
}

TEST_F(WarehouseWebTest, ManagerTimeoutKeepsFileResultAndDoesNotDisturbReadyNavigation) {
  inspect_server = peer->create_service<Request>("/k1muse/task/control",
    [](rclcpp::Service<Request>::SharedPtr, std::shared_ptr<rmw_request_id_t>, Request::Request::SharedPtr) {});
  ASSERT_TRUE(until([this] { return inspector_ready(); }));
  set_navigation_ready();
  ASSERT_TRUE(call("warehouse_get", {{"map_id", map}}).accepted);
  // An online but unresponsive manager must receive no request from file get.
  EXPECT_FALSE(inspecting());
  const auto result = completed(); EXPECT_EQ(result["status"], "succeeded");
  EXPECT_FALSE(result["result"].contains("manager"));
  EXPECT_TRUE(navigation_ready()); EXPECT_EQ(mode(), "IDLE");
}

TEST_F(WarehouseWebTest, BusySyncAndOversizedOrDuplicateKeyRequestsNeverStartHelper) {
  business(true);
  EXPECT_FALSE(call("warehouse_sync", sync_args()).accepted); EXPECT_LE(helper_pid(), 0);
  business(false);
  auto request = std::make_shared<Request::Request>(); request->operation = "warehouse_sync";
  request->client_id = "warehouse-browser"; request->token = token; request->request_id = "invalid";
  request->arguments = std::string(65537, ' ');
  EXPECT_EQ(send(request).error, "warehouse_too_large"); EXPECT_LE(helper_pid(), 0);
  request->arguments = "{\"map_id\":\"a\",\"map_id\":\"b\"}";
  EXPECT_EQ(send(request).error, "warehouse_invalid: duplicate key"); EXPECT_LE(helper_pid(), 0);
  EXPECT_FALSE(call("warehouse_get", {{"map_id", "not-listed"}}).accepted);
}

TEST_F(WarehouseWebTest, QuietSessionKeepsTokenButStopsDisplayForwarding) {
  ASSERT_TRUE(call("set_views", {{"telemetry", true}}).accepted);
  EXPECT_TRUE(views_enabled()); age_session(); health();
  EXPECT_FALSE(views_enabled()); EXPECT_TRUE(session_retained());
  EXPECT_TRUE(call("get_operation").accepted);
}

TEST_F(WarehouseWebTest, ManualWatchdogDoesNotExpireViewingSession) {
  stale_manual(); EXPECT_FALSE(manual_enabled()); EXPECT_TRUE(session_retained());
}

TEST_F(WarehouseWebTest, OnlyExplicitStaleClaimReplacesTokenAndPreservesBusiness) {
  EXPECT_FALSE(other_claim().accepted);
  reserve_context(); age_session(); health(); EXPECT_TRUE(session_retained());
  const auto claim = other_claim(); ASSERT_TRUE(claim.accepted);
  EXPECT_NE(Json::parse(claim.result).at("token"), token);
  EXPECT_TRUE(same_context()); EXPECT_FALSE(manual_enabled());
  EXPECT_FALSE(call("set_views").accepted);
}

TEST_F(WarehouseWebTest, MappingOriginUsesFreshPoseAndReleasesStartupSubscription) {
  auto source = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/pose", 1);
  geometry_msgs::msg::PoseWithCovarianceStamped pose; pose.header.frame_id = "map";
  pose.pose.pose.orientation.w = 1; pose.header.stamp = peer->now();
  prepare_origin();
  ASSERT_TRUE(until([&] {return source->get_subscription_count() > 0;}));
  source->publish(pose); executor.spin_some(); EXPECT_FALSE(origin_ready());
  pose.header.stamp = peer->now(); source->publish(pose);
  ASSERT_TRUE(until([&] {return origin_ready();}));
  EXPECT_FALSE(has_origin_subscription());
  EXPECT_EQ(points()["建图起点"], (Json{{"x", 0.}, {"y", 0.}, {"yaw", 0.}}));
}

TEST_F(WarehouseWebTest, NonzeroStartupPoseFailsInsteadOfInventingOrigin) {
  auto source = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/pose", 1);
  prepare_origin(); ASSERT_TRUE(until([&] {return source->get_subscription_count() > 0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose; pose.header.frame_id = "map";
  pose.header.stamp = peer->now(); pose.pose.pose.orientation.w = 1; pose.pose.pose.position.x = 1;
  source->publish(pose); const auto result = completed();
  EXPECT_EQ(result["status"], "failed"); EXPECT_FALSE(origin_ready());
  EXPECT_FALSE(has_origin_subscription()); EXPECT_TRUE(points().empty());
}

TEST_F(WarehouseWebTest, OfflineInventoryCanBeEditedWithoutManagerOrNavigation) {
  offline_inventory_round_trip();
}
