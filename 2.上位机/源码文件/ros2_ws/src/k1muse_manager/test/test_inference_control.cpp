#include <gtest/gtest.h>
#include "k1muse_manager/task_manager_node.hpp"
#include "k1muse_manager/inference_control.hpp"
#include "k1muse_manager/voice_command_node.hpp"
#include <k1muse_interfaces/action/fetch_drug.hpp>
#include <k1muse_interfaces/srv/web_request.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <thread>
#include <utility>
#include <unistd.h>

namespace
{
using Control = k1muse_interfaces::srv::WebRequest;
using Listening = std_srvs::srv::SetBool;
using Fetch = k1muse_interfaces::action::FetchDrug;
using Json = k1muse_manager::IntentJson;
using namespace std::chrono_literals;

class QrPermitTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("qr_permit_test");
    owner = std::make_unique<k1muse_manager::InferenceControl>(*node);
    peer = std::make_shared<rclcpp::Node>("qr_permit_peer");
    client = peer->create_client<Control>("/k1muse/task/inference/control");
    cv = peer->create_service<Listening>("/k1muse/perception/cv/set_enabled",
      [this](Listening::Request::SharedPtr request, Listening::Response::SharedPtr response) {
        response->success = !(reject_close && !request->data);
        if (response->success) {cv_enabled = request->data;}
      });
    vision = peer->create_service<Control>("/k1muse/perception/yolo/control",
      [this](Control::Request::SharedPtr request, Control::Response::SharedPtr response) {
        response->accepted = true; response->result = "{}";
        auto release = std::make_shared<Control::Request>();
        release->operation = "release"; release->client_id = "yolo_detector";
        release->arguments = Json{{"work_id", Json::parse(request->arguments)["work_id"]},
          {"outcome", "succeeded"}}.dump();
        client->async_send_request(release);
      });
    executor.add_node(node); executor.add_node(peer);
    ASSERT_TRUE(until([this] {return client->service_is_ready();}));
    ASSERT_TRUE(call("initialize", {{"enable_voice",false},{"enable_yolo",true}})->accepted);
    ASSERT_TRUE(until([this] {return owner->idle();}));
  }
  bool until(const std::function<bool()> & condition)
  {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some(); if (condition()) {return true;}
      std::this_thread::sleep_for(1ms);
    }
    return condition();
  }
  Control::Response::SharedPtr call(const std::string & operation, Json args)
  {
    auto request = std::make_shared<Control::Request>();
    request->operation = operation; request->client_id = "yolo_detector";
    request->arguments = args.dump();
    auto response = client->async_send_request(request);
    if (!until([&] {return response.wait_for(0s) == std::future_status::ready;})) {return nullptr;}
    return response.get();
  }
  bool scan(bool enabled)
  {
    bool finished = false, success = false;
    owner->scan(enabled, "task:cv", [&](bool ok) {success = ok; finished = true;});
    return until([&] {return finished;}) && success;
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr node, peer;
  std::unique_ptr<k1muse_manager::InferenceControl> owner;
  rclcpp::Client<Control>::SharedPtr client;
  rclcpp::Service<Control>::SharedPtr vision;
  rclcpp::Service<Listening>::SharedPtr cv;
  bool cv_enabled{false}, reject_close{false};
};

TEST_F(QrPermitTest, YoloReleaseKeepsTaskQrActiveAndCvStopDoesNotReleaseYolo)
{
  ASSERT_TRUE(scan(true)); EXPECT_TRUE(cv_enabled);
  ASSERT_TRUE(call("acquire", {{"stage","vision"},{"work_id","vision1"}})->accepted);
  EXPECT_FALSE(owner->idle()); EXPECT_TRUE(owner->owns_scan("task:cv"));
  ASSERT_TRUE(call("release", {{"work_id","vision1"}})->accepted);
  EXPECT_TRUE(owner->idle()); EXPECT_TRUE(cv_enabled); EXPECT_TRUE(owner->owns_scan("task:cv"));
  ASSERT_TRUE(call("acquire", {{"stage","vision"},{"work_id","vision2"}})->accepted);
  ASSERT_TRUE(scan(false)); EXPECT_FALSE(cv_enabled); EXPECT_FALSE(owner->idle());
  ASSERT_TRUE(call("release", {{"work_id","vision2"}})->accepted);
  EXPECT_TRUE(owner->idle()); EXPECT_FALSE(owner->owns_scan("task:cv"));
}

TEST_F(QrPermitTest, FailedCvCloseRetainsOwnershipUntilAcknowledged)
{
  ASSERT_TRUE(scan(true));
  ASSERT_TRUE(call("acquire", {{"stage","vision"},{"work_id","vision"}})->accepted);
  reject_close = true; EXPECT_FALSE(scan(false));
  EXPECT_TRUE(cv_enabled); EXPECT_TRUE(owner->owns_scan("task:cv"));
  ASSERT_TRUE(call("release", {{"work_id","vision"}})->accepted);
  EXPECT_FALSE(owner->idle());
  reject_close = false; ASSERT_TRUE(scan(false));
  EXPECT_FALSE(cv_enabled); EXPECT_FALSE(owner->owns_scan("task:cv")); EXPECT_TRUE(owner->idle());
}

TEST_F(QrPermitTest, OperatorRecoveryClearsCvBlockOnlyAfterProviderStop)
{
  auto yolo=peer->create_service<Listening>("/k1muse/perception/yolo/set_enabled",
    [](Listening::Request::SharedPtr request,Listening::Response::SharedPtr response) {response->success=!request->data;});
  ASSERT_TRUE(scan(true));reject_close=true;EXPECT_FALSE(scan(false));
  EXPECT_TRUE(owner->owns_scan("task:cv"));
  bool finished=false,success=false;
  owner->recover([&](bool ok) {finished=true;success=ok;});
  ASSERT_TRUE(until([&] {return finished;}));EXPECT_FALSE(success);
  EXPECT_TRUE(owner->owns_scan("task:cv"));
  reject_close=false;finished=false;
  owner->recover([&](bool ok) {finished=true;success=ok;});
  ASSERT_TRUE(until([&] {return finished;}));EXPECT_TRUE(success);
  EXPECT_FALSE(cv_enabled);EXPECT_FALSE(owner->owns_scan("task:cv"));EXPECT_TRUE(owner->idle());
}

TEST_F(QrPermitTest, FailedVisionReleaseNotifiesTaskOnceAfterActualStop)
{
  int failures=0;std::string reason;
  owner->on_vision_failure([&](const std::string & error) {++failures;reason=error;});
  ASSERT_TRUE(call("acquire", {{"stage","vision"},{"work_id","failed_vision"}})->accepted);
  ASSERT_TRUE(call("release", {{"work_id","failed_vision"},{"outcome","failed"},{"error","tracker_fault"}})->accepted);
  EXPECT_EQ(failures,1);EXPECT_EQ(reason,"tracker_fault");EXPECT_TRUE(owner->idle());
  ASSERT_TRUE(call("release", {{"work_id","failed_vision"},{"outcome","failed"}})->accepted);
  EXPECT_EQ(failures,1);
  EXPECT_FALSE(call("acquire", {{"stage","vision"},{"work_id","after_failure"}})->accepted);
}

class InferenceTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    auto artifacts = std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    dir = std::string(artifacts ? artifacts : "/tmp") + "/inference-XXXXXX";
    ASSERT_NE(::mkdtemp(dir.data()), nullptr);
    std::ofstream(dir + "/voice_intent.default.yaml") << "startup_mode: rules\n";
    k1muse_manager::VoiceCloudConfig config(dir + "/cloud_api.yaml", dir + "/cloud_prompt.yaml");
    auto fields = k1muse_manager::CloudConfig{}.public_json(); fields.erase("api_key_set");
    fields["api_key"] = "isolated-test-key"; config.save_api(fields);
    config.save_prompt({{"system_prompt", "测试"}});
    options.parameter_overrides({rclcpp::Parameter("address_word", "小赛"),
      rclcpp::Parameter("navigate_word", "去"), rclcpp::Parameter("cancel_navigation_word", "取消导航"),
      rclcpp::Parameter("drug_catalog_file", std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR) + "/drug_catalog.yaml"),
      rclcpp::Parameter("intent_config_file", dir + "/voice_intent.yaml"),
      rclcpp::Parameter("cloud_config_file", dir + "/cloud_api.yaml"),
      rclcpp::Parameter("cloud_prompt_file", dir + "/cloud_prompt.yaml")});
    std::filesystem::copy_file(std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR)+"/drug_catalog.default.yaml",dir+"/drug_catalog.yaml");
    rclcpp::NodeOptions manager_options;
    manager_options.parameter_overrides({rclcpp::Parameter("drug_catalog_file",dir+"/drug_catalog.yaml")});
    manager = k1muse_manager::make_task_manager_node(manager_options);
    peer = std::make_shared<rclcpp::Node>("inference_test_peer");
    control = peer->create_client<Control>("/k1muse/task/inference/control");
    intent = peer->create_client<Control>("/k1muse/voice/intent/control");
    status_sub = peer->create_subscription<std_msgs::msg::String>("/k1muse/task/inference/status",
      rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::String::ConstSharedPtr message) {
        state = Json::parse(message->data); states.push_back(state);
      });
    input = peer->create_service<Control>("/k1muse/voice/input/control", [this](Control::Request::SharedPtr request, Control::Response::SharedPtr response) {
      response->accepted = true; response->result = "{\"status\":\"running\"}";
      auto args = Json::parse(request->arguments);
      auto release = std::make_shared<Control::Request>();
      release->operation = "release"; release->client_id = "voice_input"; release->request_id = "prepared";
      release->arguments = Json{{"work_id", args["work_id"]}, {"outcome", "succeeded"}}.dump();
      control->async_send_request(release);
    });
    vision = peer->create_service<Control>("/k1muse/perception/yolo/control",
      [this](Control::Request::SharedPtr request, Control::Response::SharedPtr response) {
        response->accepted = true; response->result = "{\"status\":\"running\"}";
        auto done = std::make_shared<Control::Request>();
        done->operation = "release"; done->client_id = "yolo_detector"; done->request_id = "vision_prepared";
        done->arguments = Json{{"work_id", Json::parse(request->arguments)["work_id"]},
          {"outcome", "succeeded"}}.dump();
        control->async_send_request(done);
      });
    listening = peer->create_service<Listening>("/k1muse/voice/input/set_listening",
      [this](std::shared_ptr<rmw_request_id_t> header, Listening::Request::SharedPtr request) {
        if(capture_unavailable) {
          enabled=false;Listening::Response response;response.success=!request->data;
          response.message="capture_unavailable: ALSA capture failed: No such device";
          listening->send_response(*header,response);return;
        }
        if ((!request->data && hold_pause) || (request->data && hold_resume)) {
          pending_header = header; pending_target = request->data; return;
        }
        enabled = request->data; Listening::Response response; response.success = true;
        listening->send_response(*header, response);
      });
    fetch = rclcpp_action::create_server<Fetch>(peer, "/k1muse/task/fetch_drug",
      [this](const auto &, auto goal) {drugs.push_back(goal->items.front().drug_name);
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto) {return rclcpp_action::CancelResponse::ACCEPT;},
      [](auto goal) {auto result = std::make_shared<Fetch::Result>(); goal->succeed(result);});
    executor.add_node(manager); executor.add_node(peer); create_voice();
    ASSERT_TRUE(until([&] {return control->service_is_ready() && intent->service_is_ready();}));
  }
  void TearDown() override
  {
    executor.remove_node(voice); executor.remove_node(manager); executor.remove_node(peer);
    voice.reset(); manager.reset(); peer.reset(); std::filesystem::remove_all(dir);
  }
  void create_voice()
  {
    voice = k1muse_manager::make_voice_command_node(options,
      [this](const k1muse_manager::CloudJob & job, const std::atomic_bool & canceled) {
        if (!job.probe) {++cloud_requests;
          for (int n = 0; n < 80 && !canceled.load(); ++n) {std::this_thread::sleep_for(2ms);}
        }
        const auto content = job.probe ? R"({"unknown":0})" :
          R"({"fetch":[["酒精",1]]})";
        return k1muse_manager::CloudReply{job.probe ? 200L : cloud_http.load(),
          Json{{"choices", {{{"finish_reason", "stop"}, {"message", {{"content", content}}}}}}}.dump(), {}};
      }, [this](const std::string & work,const Json & catalog) {restart_work = work; restart_catalog=catalog;},
      std::exchange(restart_work, {}),restart_catalog);
    executor.add_node(voice);
  }
  bool until(std::function<bool()> condition, std::chrono::milliseconds duration = 3000ms)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    do {executor.spin_some(); if (condition()) {return true;} std::this_thread::sleep_for(2ms);}
    while (std::chrono::steady_clock::now() < end);
    return condition();
  }
  auto send(const std::string & operation, Json args = Json::object(),
    const std::string & role = "voice_input")
  {
    auto request = std::make_shared<Control::Request>(); request->operation = operation;
    request->client_id = role; request->arguments = args.dump();
    request->request_id = "request_" + std::to_string(++sequence);
    return control->async_send_request(request);
  }
  Control::Response request(const std::string & operation, Json args = Json::object(),
    const std::string & role = "voice_input")
  {
    auto future = send(operation, args, role);
    EXPECT_TRUE(until([&] {return future.wait_for(0ms) == std::future_status::ready;}));
    return *future.get();
  }
  void initialize(bool voice_enabled = true, bool yolo_enabled = false)
  {
    ASSERT_TRUE(request("initialize", {{"enable_voice", voice_enabled}, {"enable_yolo", yolo_enabled}}).accepted);
    ASSERT_TRUE(until([&] {return state.value("phase", "") == (voice_enabled ? "wake_wait" : "idle");}));
  }
  void ack()
  {
    enabled = pending_target; Listening::Response response; response.success = true;
    listening->send_response(*pending_header, response); pending_header.reset();
  }
  std::string dir; rclcpp::NodeOptions options;
  std::shared_ptr<rclcpp::Node> manager, peer, voice;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Client<Control>::SharedPtr control, intent;
  rclcpp::Service<Control>::SharedPtr input, vision;
  rclcpp::Service<Listening>::SharedPtr listening;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub;
  rclcpp_action::Server<Fetch>::SharedPtr fetch;
  std::shared_ptr<rmw_request_id_t> pending_header;
  bool hold_pause{false}, hold_resume{false}, enabled{false}, pending_target{false};
  bool capture_unavailable{false};
  int sequence{0}; std::atomic<int> cloud_requests{0}; std::atomic<long> cloud_http{200};
  Json state = Json::object(); std::vector<Json> states; std::vector<std::string> drugs;
  std::string restart_work;
  Json restart_catalog;
};

TEST_F(InferenceTest, InitialPreparationSharesManagerCatalogAndRestartKeepsItAfterDiskChanges)
{
  initialize();
  const auto loaded=[&]() {
    auto req=std::make_shared<Control::Request>();req->operation="get_config";
    req->request_id="catalog-read-"+std::to_string(++sequence);req->arguments="{}";
    auto future=intent->async_send_request(req);
    EXPECT_TRUE(until([&]{return future.wait_for(0ms)==std::future_status::ready;}));
    return Json::parse(future.get()->result).at("drug_catalog");
  };
  const auto before=loaded();ASSERT_EQ(before["drugs"].size(),4u);EXPECT_EQ(before["error"],"");
  std::ofstream(dir+"/drug_catalog.yaml")<<"drugs: []\n";
  auto req=std::make_shared<Control::Request>();req->operation="restart_node";
  req->request_id="catalog-restart";req->arguments="{}";
  auto future=intent->async_send_request(req);
  ASSERT_TRUE(until([&]{return future.wait_for(0ms)==std::future_status::ready;}));
  ASSERT_TRUE(future.get()->accepted);
  executor.remove_node(voice);voice.reset();create_voice();
  ASSERT_TRUE(until([&]{return state["phase"]=="wake_wait";}));
  EXPECT_EQ(loaded(),before);
}

TEST_F(InferenceTest, GrantsOnlyAfterPauseAndDoesNotGrantWhileResuming)
{
  initialize(); hold_pause = true;
  auto grant = send("acquire", {{"work_id", "a"}, {"stage", "speech"}});
  ASSERT_TRUE(until([&] {return pending_header != nullptr;}));
  EXPECT_EQ(grant.wait_for(0ms), std::future_status::timeout);
  EXPECT_FALSE(request("acquire", {{"work_id", "b"}, {"stage", "speech"}}).accepted);
  ack(); ASSERT_TRUE(until([&] {return grant.wait_for(0ms) == std::future_status::ready;}));
  EXPECT_TRUE(grant.get()->accepted); EXPECT_FALSE(enabled);
  EXPECT_EQ(state["phase"], "speech");
  EXPECT_TRUE(state["input_enabled"].get<bool>());
  EXPECT_TRUE(request("speech_done", {{"work_id", "a"}}).accepted);
  hold_resume = true;
  EXPECT_TRUE(request("asr_done", {{"work_id", "a"}, {"text", ""}}).accepted);
  ASSERT_TRUE(until([&] {return pending_header != nullptr;}));
  EXPECT_FALSE(request("acquire", {{"work_id", "b"}, {"stage", "speech"}}).accepted);
  ack(); ASSERT_TRUE(until([&] {return state["phase"] == "wake_wait";}));
  EXPECT_TRUE(enabled);
}

TEST_F(InferenceTest, RulesHandoffKeepsReservationAndRawTranscriptDoesNotSubmitAgain)
{
  initialize(); states.clear();
  ASSERT_TRUE(request("acquire", {{"work_id", "a"}, {"stage", "speech"}}).accepted);
  ASSERT_TRUE(request("speech_done", {{"work_id", "a"}}).accepted);
  ASSERT_TRUE(request("asr_done", {{"work_id", "a"}, {"text", "帮我拿酒精"}}).accepted);
  ASSERT_TRUE(until([&] {return drugs.size() == 1 && state["phase"] == "wake_wait";}));
  EXPECT_EQ(drugs.front(), "酒精");
  bool saw_asr = false, saw_intent = false;
  for (const auto & value : states) {
    if (value["phase"] == "asr") {saw_asr = true;}
    if (value["phase"] == "intent") {saw_intent = true; EXPECT_EQ(value["work_id"], "a");}
    if (saw_asr && !saw_intent) {EXPECT_FALSE(value["input_enabled"].get<bool>());}
  }
  EXPECT_TRUE(saw_intent);
  EXPECT_TRUE(request("asr_done", {{"work_id", "a"}, {"text", "帮我拿酒精"}}).accepted);
  auto raw = peer->create_publisher<std_msgs::msg::String>("/k1muse/voice/transcript", 1);
  std_msgs::msg::String message; message.data = "帮我拿酒精"; raw->publish(message);
  until([] {return false;}, 80ms); EXPECT_EQ(drugs.size(), 1U);
  EXPECT_EQ(raw->get_subscription_count(), 0U);
}

TEST_F(InferenceTest, DebugTextUsesOneIntentPermitAndRejectsBusySpeech)
{
  initialize();
  ASSERT_TRUE(request("acquire",{{"work_id","mic"},{"stage","speech"}}).accepted);
  const Json text={{"work_id","debug"},{"text","帮我拿酒精"}};
  EXPECT_EQ(request("inject_text",text,"web_operator").error,"inference_busy");
  ASSERT_TRUE(request("release",{{"work_id","mic"},{"outcome","succeeded"}}).accepted);
  ASSERT_TRUE(until([&] {return state["phase"]=="wake_wait";}));
  states.clear();
  ASSERT_TRUE(request("inject_text",text,"web_operator").accepted);
  ASSERT_TRUE(until([&] {return drugs.size()==1 && state["phase"]=="wake_wait";}));
  EXPECT_EQ(drugs.front(),"酒精");
  EXPECT_TRUE(std::any_of(states.begin(),states.end(),[](const auto & value) {
    return value["phase"]=="intent" && value["work_id"]=="debug";
  }));
  EXPECT_FALSE(std::any_of(states.begin(),states.end(),[](const auto & value) {
    return value["phase"]=="speech" || value["phase"]=="asr";
  }));
}

TEST_F(InferenceTest, CloudFailureFallsBackOnceWithoutReleasingBetweenStages)
{
  // Restart only the isolated command fixture with a persisted cloud startup choice.
  executor.remove_node(voice); voice.reset();
  std::ofstream(dir + "/voice_intent.yaml") << "startup_mode: cloud\n";
  cloud_http = 401; create_voice(); initialize();
  ASSERT_TRUE(request("acquire", {{"work_id", "a"}, {"stage", "speech"}}).accepted);
  ASSERT_TRUE(request("speech_done", {{"work_id", "a"}}).accepted);
  ASSERT_TRUE(request("asr_done", {{"work_id", "a"}, {"text", "帮我拿酒精"}}).accepted);
  ASSERT_TRUE(until([&] {return cloud_requests.load() == 1;}));
  EXPECT_FALSE(enabled); EXPECT_EQ(state["phase"], "intent");
  EXPECT_FALSE(request("acquire", {{"work_id", "b"}, {"stage", "speech"}}).accepted);
  EXPECT_TRUE(request("asr_done", {{"work_id", "a"}, {"text", "帮我拿酒精"}}).accepted);
  ASSERT_TRUE(until([&] {return state["phase"] == "wake_wait" && drugs.size() == 1;}));
  EXPECT_EQ(cloud_requests.load(), 1); EXPECT_EQ(drugs.size(), 1U);
}

TEST_F(InferenceTest, OldReleaseCannotFreeNewWork)
{
  initialize();
  ASSERT_TRUE(request("acquire", {{"work_id", "a"}, {"stage", "speech"}}).accepted);
  ASSERT_TRUE(request("speech_done", {{"work_id", "a"}}).accepted);
  ASSERT_TRUE(request("asr_done", {{"work_id", "a"}, {"text", ""}}).accepted);
  ASSERT_TRUE(until([&] {return state["phase"] == "wake_wait";}));
  ASSERT_TRUE(request("acquire", {{"work_id", "b"}, {"stage", "speech"}}).accepted);
  EXPECT_TRUE(request("release", {{"work_id", "a"}}, "voice_command").accepted);
  EXPECT_EQ(state["phase"], "speech"); EXPECT_EQ(state["work_id"], "b");
  EXPECT_FALSE(request("release", {{"work_id", "b"}}, "voice_command").accepted);
  EXPECT_EQ(state["phase"], "speech");
}

TEST_F(InferenceTest, PauseTimeoutBlocksAndLateAckCannotGrant)
{
  initialize(); hold_pause = true;
  const auto result = request("acquire", {{"work_id", "a"}, {"stage", "speech"}});
  EXPECT_FALSE(result.accepted); EXPECT_EQ(result.error, "pause_not_acknowledged");
  ASSERT_TRUE(until([&] {return state["phase"] == "blocked";}));
  ack(); until([] {return false;}, 30ms);
  EXPECT_EQ(state["phase"], "blocked");
  EXPECT_FALSE(request("acquire", {{"work_id", "b"}, {"stage", "speech"}}).accepted);
}

TEST_F(InferenceTest, CombinedPreparationIsOrderedAndVisionExcludesAsr)
{
  initialize(true, true);
  std::vector<std::string> owners;
  for (const auto & s : states) {
    if (s["phase"] == "preparing" && (owners.empty() || owners.back() != s["owner"])) {
      owners.push_back(s["owner"]);
    }
  }
  EXPECT_EQ(owners, (std::vector<std::string>{"voice_input", "yolo_detector", "voice_command"}));
  ASSERT_TRUE(request("acquire", {{"work_id", "vision"}, {"stage", "vision"}}, "yolo_detector").accepted);
  EXPECT_FALSE(enabled);
  EXPECT_FALSE(request("acquire", {{"work_id", "asr"}, {"stage", "speech"}}).accepted);
  EXPECT_FALSE(request("acquire", {{"work_id", "restart"}, {"stage", "restart"}}, "voice_command").accepted);
  EXPECT_TRUE(request("release", {{"work_id", "vision"}}, "yolo_detector").accepted);
  ASSERT_TRUE(until([&] {return state["phase"] == "wake_wait";}));
  ASSERT_TRUE(request("acquire", {{"work_id", "asr"}, {"stage", "speech"}}).accepted);
  EXPECT_TRUE(request("release", {{"work_id", "vision"}}, "yolo_detector").accepted);
  EXPECT_EQ(state["work_id"], "asr");
}

TEST_F(InferenceTest, SpeechReleaseConsumesWakeAndUnwokenAsrCannotAcquire)
{
  initialize(true, true);
  EXPECT_EQ(request("acquire", {{"work_id", "unwoken"}, {"stage", "asr"}}).error,
    "unsupported_stage");
  ASSERT_TRUE(request("acquire", {{"work_id", "wake"}, {"stage", "speech"}}).accepted);
  EXPECT_EQ(state["phase"], "speech");
  EXPECT_FALSE(request("acquire", {{"work_id", "v"}, {"stage", "vision"}}, "yolo_detector").accepted);
  EXPECT_FALSE(request("speech_done", {{"work_id", "wake"}}, "voice_command").accepted);
  EXPECT_FALSE(request("asr_done", {{"work_id", "wake"}, {"text", "帮我拿酒精"}}).accepted);
  ASSERT_TRUE(request("release", {{"work_id", "wake"}, {"outcome", "no_speech"}}).accepted);
  ASSERT_TRUE(until([&] {return state["phase"] == "wake_wait";}));
  EXPECT_FALSE(request("speech_done", {{"work_id", "wake"}}).accepted);
  EXPECT_TRUE(drugs.empty());
}

TEST_F(InferenceTest, VisionOnlyUsesIdleWithoutOpeningVoice)
{
  initialize(false, true);
  ASSERT_TRUE(request("acquire", {{"work_id", "v"}, {"stage", "vision"}}, "yolo_detector").accepted);
  EXPECT_EQ(state["phase"], "vision"); EXPECT_FALSE(enabled);
  EXPECT_FALSE(request("acquire", {{"work_id", "a"}, {"stage", "speech"}}).accepted);
  EXPECT_TRUE(request("release", {{"work_id", "v"}}, "yolo_detector").accepted);
  ASSERT_TRUE(until([&] {return state["phase"] == "idle";})); EXPECT_FALSE(enabled);
}

TEST_F(InferenceTest, ConfirmedCaptureFailureKeepsVisionPermitsAndDisablesWake)
{
  initialize(true,true);
  ASSERT_TRUE(request("acquire",{{"work_id","first_box"},{"stage","vision"}},"yolo_detector").accepted);
  capture_unavailable=true;
  ASSERT_TRUE(request("release",{{"work_id","first_box"}},"yolo_detector").accepted);
  ASSERT_TRUE(until([&]{return state.value("phase","")=="idle";}));
  EXPECT_FALSE(state["input_enabled"].get<bool>());
  EXPECT_EQ(state["last_error"],"capture_unavailable: ALSA capture failed: No such device");
  ASSERT_TRUE(request("acquire",{{"work_id","second_box"},{"stage","vision"}},"yolo_detector").accepted);
  EXPECT_EQ(state["phase"],"vision");
  ASSERT_TRUE(request("release",{{"work_id","second_box"}},"yolo_detector").accepted);
  ASSERT_TRUE(until([&]{return state.value("phase","")=="idle";}));
  EXPECT_FALSE(request("acquire",{{"work_id","wake_after_failure"},{"stage","speech"}}).accepted);
  ASSERT_TRUE(request("inject_text",{{"work_id","debug_after_capture_failure"},{"text","帮我拿酒精"}},"web_operator").accepted);
  ASSERT_TRUE(until([&] {return drugs.size()==1 && state["phase"]=="idle";}));
  EXPECT_EQ(drugs.front(),"酒精");
  EXPECT_FALSE(state["input_enabled"].get<bool>());
}

TEST_F(InferenceTest, StoppedCaptureStillAcknowledgesPauseBeforeVision)
{
  initialize(true,true);capture_unavailable=true;
  ASSERT_TRUE(request("acquire",{{"work_id","after_capture_stop"},{"stage","vision"}},"yolo_detector").accepted);
  EXPECT_EQ(state["phase"],"vision");EXPECT_FALSE(enabled);
  ASSERT_TRUE(request("release",{{"work_id","after_capture_stop"}},"yolo_detector").accepted);
  ASSERT_TRUE(until([&]{return state.value("phase","")=="idle";}));
  EXPECT_FALSE(state["input_enabled"].get<bool>());
  EXPECT_FALSE(request("acquire",{{"work_id","new_speech"},{"stage","speech"}}).accepted);
}

TEST_F(InferenceTest, BringupAutoInitializeWaitsForSelectedServicesThenStopsWaiting)
{
  executor.remove_node(manager); manager.reset();
  rclcpp::NodeOptions automatic;
  automatic.parameter_overrides({rclcpp::Parameter("inference_auto_initialize", true),
    rclcpp::Parameter("inference_enable_voice", false),
    rclcpp::Parameter("inference_enable_yolo", true)});
  manager = k1muse_manager::make_task_manager_node(automatic); executor.add_node(manager);
  ASSERT_TRUE(until([&] {return state.value("phase", "") == "idle";}));
  EXPECT_FALSE(request("initialize", {{"enable_voice", false}, {"enable_yolo", true}}).accepted);
  EXPECT_TRUE(request("acquire", {{"work_id", "auto_v"}, {"stage", "vision"}}, "yolo_detector").accepted);
}

TEST_F(InferenceTest, RestartReplacesIntentAndHoldsThroughNewInstancePreparation)
{
  executor.remove_node(voice); voice.reset();
  std::ofstream(dir + "/voice_intent.yaml") << "startup_mode: cloud\n";
  create_voice(); initialize(true, true);
  ASSERT_TRUE(request("acquire", {{"work_id", "old"}, {"stage", "speech"}}).accepted);
  ASSERT_TRUE(request("speech_done", {{"work_id", "old"}}).accepted);
  ASSERT_TRUE(request("asr_done", {{"work_id", "old"}, {"text", "帮我拿酒精"}}).accepted);
  ASSERT_TRUE(until([&] {return cloud_requests.load() == 1;}));
  auto restart = std::make_shared<Control::Request>();
  restart->operation = "restart_node"; restart->request_id = "restart_request"; restart->arguments = "{}";
  auto future = intent->async_send_request(restart);
  ASSERT_TRUE(until([&] {return future.wait_for(0ms) == std::future_status::ready;}));
  ASSERT_TRUE(future.get()->accepted); ASSERT_FALSE(restart_work.empty());
  ASSERT_TRUE(until([&] {return state["phase"] == "restarting";}));
  EXPECT_EQ(state["work_id"], restart_work); EXPECT_FALSE(enabled);
  EXPECT_FALSE(request("acquire", {{"work_id", "v"}, {"stage", "vision"}}, "yolo_detector").accepted);
  EXPECT_TRUE(request("release", {{"work_id", "old"}}, "voice_command").accepted);
  EXPECT_EQ(state["phase"], "restarting");
  executor.remove_node(voice); voice.reset(); create_voice();
  ASSERT_TRUE(until([&] {return state["phase"] == "wake_wait";}));
  EXPECT_TRUE(enabled); EXPECT_TRUE(drugs.empty());
}
}  // namespace

TEST(InferenceBusiness, HoldsSpeechOffUntilBusinessActuallyFinishes)
{
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("business_permit_test");
  auto owner=std::make_unique<k1muse_manager::InferenceControl>(*node);
  auto peer=std::make_shared<rclcpp::Node>("business_permit_peer");
  auto client=peer->create_client<Control>("/k1muse/task/inference/control");
  auto prepare=[&](const std::string &role,Control::Request::SharedPtr request,Control::Response::SharedPtr response) {
      response->accepted=true;response->result="{}";
      auto release=std::make_shared<Control::Request>();release->client_id=role;release->operation="release";
      release->arguments=Json{{"work_id",Json::parse(request->arguments).at("work_id")},{"outcome","succeeded"}}.dump();
      client->async_send_request(release);
    };
  auto input=peer->create_service<Control>("/k1muse/voice/input/control",
    [&](Control::Request::SharedPtr request,Control::Response::SharedPtr response){prepare("voice_input",request,response);});
  auto intent=peer->create_service<Control>("/k1muse/voice/intent/control",
    [&](Control::Request::SharedPtr request,Control::Response::SharedPtr response){prepare("voice_command",request,response);});
  bool listening=false;
  auto listen=peer->create_service<Listening>("/k1muse/voice/input/set_listening",
    [&](Listening::Request::SharedPtr request,Listening::Response::SharedPtr response) {
      listening=request->data;response->success=true;
    });
  Json state;
  auto status=peer->create_subscription<std_msgs::msg::String>("/k1muse/task/inference/status",
    rclcpp::QoS(1).reliable().transient_local(),[&](std_msgs::msg::String::ConstSharedPtr m){state=Json::parse(m->data);});
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);executor.add_node(peer);
  auto until=[&](const std::function<bool()> &condition) {
      const auto end=std::chrono::steady_clock::now()+3s;
      while(std::chrono::steady_clock::now()<end) {executor.spin_some();if(condition())return true;std::this_thread::sleep_for(1ms);}
      return condition();
    };
  auto call=[&](const std::string &operation,Json args) {
      auto request=std::make_shared<Control::Request>();
      request->client_id=args.value("stage",std::string())=="restart" ? "voice_command" : "voice_input";
      request->operation=operation;request->arguments=args.dump();auto future=client->async_send_request(request);
      EXPECT_TRUE(until([&]{return future.wait_for(0ms)==std::future_status::ready;}));return future.get()->accepted;
    };
  ASSERT_TRUE(until([&]{return client->service_is_ready();}));
  ASSERT_TRUE(call("initialize",{{"enable_voice",true},{"enable_yolo",false}}));
  ASSERT_TRUE(until([&]{return state.value("phase","")=="wake_wait";}));
  ASSERT_TRUE(call("acquire",{{"stage","speech"},{"work_id","utterance"}}));
  owner->business(true);
  ASSERT_TRUE(call("release",{{"work_id","utterance"},{"outcome","no_speech"}}));
  ASSERT_TRUE(until([&]{return state.value("phase","")=="idle";}));
  EXPECT_FALSE(listening);EXPECT_TRUE(owner->navigation_available());
  EXPECT_FALSE(call("acquire",{{"stage","speech"},{"work_id","new_utterance"}}));
  EXPECT_FALSE(call("acquire",{{"stage","restart"},{"work_id","restart_during_business"}}));
  owner->business(false);
  ASSERT_TRUE(until([&]{return state.value("phase","")=="wake_wait";}));
  EXPECT_TRUE(listening);
  executor.remove_node(node);executor.remove_node(peer);owner.reset();rclcpp::shutdown();
}
