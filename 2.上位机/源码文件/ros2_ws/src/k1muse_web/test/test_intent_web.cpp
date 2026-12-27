#include <gtest/gtest.h>
#define K1MUSE_WEB_NO_MAIN
#include "../src/web_operator.cpp"
#include <thread>
#include <filesystem>
#include <fstream>

class IntentWebTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    dir = "/tmp/web-intent-XXXXXX";
    ASSERT_NE(mkdtemp(dir.data()), nullptr);
    web = std::make_shared<WebOperator>(rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("config_dir",dir)}));
    peer = std::make_shared<rclcpp::Node>("intent_web_test");
    client = peer->create_client<Request>("/k1muse/web/request");
    executor.add_node(web); executor.add_node(peer);
    ASSERT_TRUE(until([&] { return client->service_is_ready(); }));
    auto claim = send("claim_control");
    ASSERT_TRUE(until([&] { return claim.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
    token = Json::parse(claim.get()->result).at("token");
  }
  void prepare_fetch_navigation() {
    web->health_->cancel(); web->mode_="NAVIGATION";
    web->navigation_prepared_=web->navigation_ready_=true;
  }
  std::string brief() const {return web->operation_state().dump();}
  Json file_timeout() {
    prepare_fetch_navigation();
    web->op_name_="voice_intent_save_prompt";
    web->stage_="file"; web->result_={{"status","running"}}; web->deadline_=steady()-1;
    web->gated_=false; web->tick();
    return {{"prepared",web->navigation_prepared_},{"ready",web->navigation_ready_},
      {"gated",web->gated_},{"status",web->result_["status"]}};
  }
  void TearDown() override {
    executor.remove_node(peer); executor.remove_node(web);
    client.reset(); stub.reset(); peer.reset(); web.reset();
    std::filesystem::remove_all(dir);
  }
  bool until(const std::function<bool()> &condition, double timeout = 2) {
    const auto end = steady() + timeout;
    while (steady() < end) {
      executor.spin_some(); if (condition()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return condition();
  }
  rclcpp::Client<Request>::SharedFuture send(const std::string &op,
      Json args = Json::object(), const std::string &request_id = "") {
    auto req = std::make_shared<Request::Request>();
    req->client_id = "test-client"; req->token = token; req->operation = op;
    req->arguments = args.dump(); req->request_id = request_id.empty() ? std::to_string(++sequence) : request_id;
    return client->async_send_request(req).future.share();
  }
  Request::Response call(const std::string &op, Json args = Json::object()) {
    auto future = send(op, args);
    EXPECT_TRUE(until([&] { return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }, 4));
    return *future.get();
  }
  struct Held {
    rclcpp::Service<Request>::SharedPtr service;
    std::shared_ptr<rmw_request_id_t> header;
    std::shared_ptr<Request::Request> req;
  };
  void serve() {
    stub = peer->create_service<Request>("/k1muse/voice/intent/control",
      [this](rclcpp::Service<Request>::SharedPtr service,
          std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Request::Request> req) {
        held.push_back({service, header, req});
      });
    auto discovery = peer->create_client<Request>("/k1muse/voice/intent/control");
    ASSERT_TRUE(until([&] { return discovery->service_is_ready(); }));
  }
  void reply(size_t index, bool accepted = true, std::string error = "") {
    auto &h = held.at(index); Request::Response response;
    response.accepted = accepted; response.operation_id = h.req->request_id; response.error = error;
    response.result = Json{{"status", "succeeded"}, {"saved", true}}.dump();
    h.service->send_response(*h.header, response);
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<WebOperator> web;
  rclcpp::Node::SharedPtr peer;
  rclcpp::Client<Request>::SharedPtr client;
  rclcpp::Service<Request>::SharedPtr stub;
  std::vector<Held> held;
  std::string token, dir;
  int sequence{0};
};

TEST_F(IntentWebTest, MissingVoiceAndSessionRejectWithoutChangingNavigation) {
  auto before = call("get_operation");
  auto response = call("voice_intent_check_cloud");
  EXPECT_FALSE(response.accepted); EXPECT_EQ(response.error, "voice_unavailable");
  auto after = call("get_operation");
  EXPECT_EQ(before.operation_id, after.operation_id); EXPECT_EQ(before.result, after.result);
  token = "invalid"; response = call("voice_intent_set_mode", {{"mode", "rules"}});
  EXPECT_FALSE(response.accepted); EXPECT_NE(response.error.find("session_expired"), std::string::npos);
}

TEST_F(IntentWebTest, OnlyRuntimeOperationsForwardExactArgumentsAndActualAcknowledgement) {
  serve();
  const std::vector<std::pair<std::string, std::string>> operations{
    {"voice_intent_check_cloud", "check_cloud"}, {"voice_intent_restart", "restart_node"}};
  for (size_t i = 0; i < operations.size(); ++i) {
    auto future = send(operations[i].first, {{"test_value", i}}, "intent-" + std::to_string(i));
    ASSERT_TRUE(until([&] { return held.size() == i + 1; }));
    EXPECT_EQ(held[i].req->operation, operations[i].second);
    EXPECT_EQ(Json::parse(held[i].req->arguments).at("test_value"), i);
    EXPECT_EQ(held[i].req->request_id, "intent-" + std::to_string(i));
    EXPECT_EQ(future.wait_for(std::chrono::seconds(0)), std::future_status::timeout);
    reply(i, i != 0, i == 0 ? "api_busy" : "");
    ASSERT_TRUE(until([&] { return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
    EXPECT_EQ(future.get()->accepted, i != 0);
  }
}

TEST_F(IntentWebTest, PendingIntentDoesNotBlockRenewalOrLoseFirstReplyOnConcurrentRequest) {
  serve(); auto first = send("voice_intent_check_cloud");
  ASSERT_TRUE(until([&] { return held.size() == 1; }));
  auto concurrent = call("voice_intent_check_cloud");
  EXPECT_FALSE(concurrent.accepted); EXPECT_EQ(concurrent.error, "intent_control_busy");
  EXPECT_TRUE(call("set_views", {{"intent", true}}).accepted);
  EXPECT_TRUE(call("set_teleop_enabled", {{"enabled", false}}).accepted);
  reply(0); ASSERT_TRUE(until([&] { return first.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
  EXPECT_TRUE(first.get()->accepted); EXPECT_EQ(held.size(), 1u);
}

TEST_F(IntentWebTest, DeadlineRepliesOnceAndLateResponseCannotReplaceNextCall) {
  serve(); auto first = send("voice_intent_check_cloud", {{"system_prompt", "maybe saved"}});
  ASSERT_TRUE(until([&] { return held.size() == 1; }));
  auto renewal = peer->create_wall_timer(std::chrono::milliseconds(500), [this] { send("set_views"); });
  ASSERT_TRUE(until([&] { return first.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }, 3.4));
  EXPECT_FALSE(first.get()->accepted); EXPECT_EQ(first.get()->error, "intent_control_timeout");
  auto second = send("voice_intent_check_cloud");
  ASSERT_TRUE(until([&] { return held.size() == 2; }));
  reply(0);
  executor.spin_some(); EXPECT_EQ(second.wait_for(std::chrono::seconds(0)), std::future_status::timeout);
  reply(1); ASSERT_TRUE(until([&] { return second.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
  EXPECT_TRUE(second.get()->accepted);
}

TEST_F(IntentWebTest, IntentViewIsDemandOwnedAndRenewalKeepsSamePublisher) {
  auto source = peer->create_publisher<std_msgs::msg::String>("/k1muse/voice/intent/status",
      rclcpp::QoS(1).reliable().transient_local());
  std_msgs::msg::String current; current.data = "{\"mode\":\"rules\"}"; source->publish(current);
  EXPECT_EQ(peer->count_subscribers("/k1muse/voice/intent/status"), 0u);
  EXPECT_EQ(peer->count_publishers("/k1muse/web/intent_status"), 0u);
  EXPECT_TRUE(call("set_views", {{"intent", true}}).accepted);
  std::vector<std::string> samples;
  auto reader = peer->create_subscription<std_msgs::msg::String>("/k1muse/web/intent_status",
    rclcpp::QoS(1).reliable().transient_local(), [&](std_msgs::msg::String::ConstSharedPtr m) { samples.push_back(m->data); });
  ASSERT_TRUE(until([&] { return !samples.empty(); }));
  EXPECT_EQ(samples.back(), current.data);
  auto endpoints = peer->get_publishers_info_by_topic("/k1muse/web/intent_status");
  ASSERT_EQ(endpoints.size(), 1u); auto gid = endpoints[0].endpoint_gid();
  EXPECT_TRUE(call("set_views", {{"intent", true}}).accepted);
  EXPECT_EQ(peer->get_publishers_info_by_topic("/k1muse/web/intent_status")[0].endpoint_gid(), gid);
  EXPECT_EQ(peer->count_subscribers("/map"), 0u); EXPECT_EQ(peer->count_subscribers("/odom"), 0u);
  EXPECT_EQ(peer->count_subscribers("/imu/data"), 0u);
  EXPECT_TRUE(call("set_views").accepted);
  ASSERT_TRUE(until([&] { return peer->count_publishers("/k1muse/web/intent_status") == 0; }));
  EXPECT_EQ(peer->count_subscribers("/k1muse/voice/intent/status"), 0u);
  current.data = "{\"mode\":\"cloud\"}"; source->publish(current); samples.clear();
  EXPECT_TRUE(call("set_views", {{"intent", true}}).accepted);
  ASSERT_TRUE(until([&] { return !samples.empty(); }));
  EXPECT_EQ(samples.front(), current.data);
}

TEST_F(IntentWebTest, LeaseExpiryReleasesIntentDisplay) {
  EXPECT_TRUE(call("set_views", {{"intent", true}}).accepted);
  ASSERT_TRUE(until([&] { return peer->count_publishers("/k1muse/web/intent_status") == 1; }));
  ASSERT_TRUE(until([&] { return peer->count_publishers("/k1muse/web/intent_status") == 0; }, 4.5));
  EXPECT_FALSE(call("voice_intent_check_cloud").accepted);
}

TEST_F(IntentWebTest, IntentRpcDoesNotOccupyOrFinishRunningBusinessOperation) {
  prepare_fetch_navigation();
  std::shared_ptr<rclcpp_action::ServerGoalHandle<FetchDrug>> accepted;
  auto business = rclcpp_action::create_server<FetchDrug>(peer, "/k1muse/task/fetch_drug",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const FetchDrug::Goal>) { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
    [](std::shared_ptr<rclcpp_action::ServerGoalHandle<FetchDrug>>) { return rclcpp_action::CancelResponse::ACCEPT; },
    [&accepted](std::shared_ptr<rclcpp_action::ServerGoalHandle<FetchDrug>> handle) { accepted = handle; });
  auto discovery = rclcpp_action::create_client<FetchDrug>(peer, "/k1muse/task/fetch_drug");
  ASSERT_TRUE(until([&] { return discovery->action_server_is_ready(); }));
  auto fetch = call("fetch_drug", {{"drug_name", "酒精"}}); ASSERT_TRUE(fetch.accepted);
  ASSERT_TRUE(until([&] { return static_cast<bool>(accepted); }));
  const auto before = call("get_operation"); EXPECT_EQ(Json::parse(before.result)["status"], "running");
  auto rejected = call("voice_intent_check_cloud"); EXPECT_EQ(rejected.error, "voice_unavailable");
  serve(); auto forwarded = send("voice_intent_check_cloud");
  ASSERT_TRUE(until([&] { return held.size() == 1; })); reply(0);
  ASSERT_TRUE(until([&] { return forwarded.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
  EXPECT_TRUE(forwarded.get()->accepted);
  const auto after = call("get_operation");
  EXPECT_EQ(after.operation_id, before.operation_id); EXPECT_EQ(Json::parse(after.result)["status"], "running");
  accepted->succeed(std::make_shared<FetchDrug::Result>());
}

TEST_F(IntentWebTest, FilesReadAndSaveWithoutVoiceOrModels) {
  const auto complete = [this](const std::string &operation, Json args = Json::object()) {
    auto response=call(operation,args);
    EXPECT_TRUE(response.accepted) << response.error;
    Json result;
    EXPECT_TRUE(until([&] {
      result=Json::parse(call("get_operation").result);
      return result.value("status","")!="running";
    },4));
    EXPECT_EQ(result["status"],"succeeded") << result;
    return result.value("result",Json::object());
  };
  auto value=complete("voice_intent_get");
  EXPECT_EQ(value["startup_mode"],"rules");
  EXPECT_FALSE(std::filesystem::exists(dir+"/voice_intent.yaml"));
  value=complete("voice_intent_set_mode",{{"mode","local"}});
  EXPECT_TRUE(value["saved"]); EXPECT_EQ(value["startup_mode"],"local");
  auto fields=value["cloud"]; fields.erase("api_key_set");
  fields["api_key"]="fake-secret-web-config-test";
  value=complete("voice_intent_save_cloud",fields);
  EXPECT_TRUE(value["cloud"]["api_key_set"]);
  EXPECT_EQ(value.dump().find("fake-secret"),std::string::npos);
  fields.erase("api_key"); fields["model"]="saved-new-model";
  value=complete("voice_intent_save_cloud",fields);
  EXPECT_TRUE(value["cloud"]["api_key_set"]);
  std::ifstream file(dir+"/cloud_api.yaml"); std::string disk((std::istreambuf_iterator<char>(file)),{});
  EXPECT_NE(disk.find("fake-secret-web-config-test"),std::string::npos);
  value=complete("voice_intent_save_prompt",{{"system_prompt","new base prompt"}});
  EXPECT_EQ(value["system_prompt"],"new base prompt");
  EXPECT_EQ(brief().find("new base prompt"),std::string::npos);
  EXPECT_EQ(brief().find("saved-new-model"),std::string::npos);
  fields["api_key"]="";
  value=complete("voice_intent_save_cloud",fields);
  EXPECT_FALSE(value["cloud"]["api_key_set"]);
  EXPECT_EQ(call("voice_intent_check_cloud").error,"voice_unavailable");
}

TEST_F(IntentWebTest, FileTimeoutDoesNotChangeNavigationOrMotionSource) {
  const auto value=file_timeout();
  EXPECT_TRUE(value["prepared"].get<bool>()); EXPECT_TRUE(value["ready"].get<bool>());
  EXPECT_FALSE(value["gated"].get<bool>()); EXPECT_EQ(value["status"],"failed");
}
