#include "intent_peer.hpp"
#include <gtest/gtest.h>
#include "k1muse_manager/voice_command_node.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <k1muse_interfaces/srv/web_request.hpp>
#include <k1muse_interfaces/action/fetch_drug.hpp>
#include <k1muse_interfaces/action/survey_warehouse.hpp>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <fstream>
#include <mutex>
#include <thread>
#include <unistd.h>

using namespace k1muse_manager;
namespace
{
using Control = k1muse_interfaces::srv::WebRequest;
using Fetch = k1muse_interfaces::action::FetchDrug;
using namespace std::chrono_literals;
struct MockCloud
{
  std::mutex mutex;
  std::vector<CloudJob> jobs;
  std::string content{R"({"fetch":[["酒精",1]]})"};
  std::string probe_content{R"({"unknown":0})"};
  long http_status{200};
  int delay_ms{0};
  CloudReply call(const CloudJob & job, const std::atomic_bool & canceled)
  {
    std::string value; long status; int delay;
    {std::lock_guard<std::mutex> lock(mutex);
      jobs.push_back(job); value = job.probe ? probe_content : content;
      status = http_status; delay = delay_ms;}
    for (int n = 0; n < delay && !canceled.load(); n += 2) {std::this_thread::sleep_for(2ms);}
    if (canceled.load()) {return {0, {}, "canceled"};}
    if (job.backend == "local") {return {0, value, {}};}
    return {status, IntentJson{{"choices", {{{"finish_reason", "stop"},
      {"message", {{"content", value}}}}}}}.dump(), {}};
  }
  int count() {std::lock_guard<std::mutex> lock(mutex); return static_cast<int>(jobs.size());}
};

class CloudNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    const auto * artifacts = std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    dir = std::string(artifacts ? artifacts : "/tmp") + "/cloud-node-XXXXXX";
    ASSERT_NE(::mkdtemp(dir.data()), nullptr);
    VoiceCloudConfig config(dir + "/cloud_api.yaml", dir + "/cloud_prompt.yaml");
    auto fields = CloudConfig{}.public_json(); fields.erase("api_key_set");
    fields["api_key"] = "test-key-not-a-real-credential";
    config.save_api(fields); config.save_prompt({{"system_prompt", "测试基础提示词"}});
    std::ofstream(dir + "/voice_intent.default.yaml") << "startup_mode: rules\n";
    cloud = std::make_shared<MockCloud>();
    options.parameter_overrides({
      rclcpp::Parameter("address_word", "小赛"), rclcpp::Parameter("navigate_word", "去"),
      rclcpp::Parameter("cancel_navigation_word", "取消导航"),
      rclcpp::Parameter("drug_catalog_file", std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR) + "/drug_catalog.yaml"),
      rclcpp::Parameter("intent_config_file", dir + "/voice_intent.yaml"),
      rclcpp::Parameter("cloud_config_file", dir + "/cloud_api.yaml"),
      rclcpp::Parameter("cloud_prompt_file", dir + "/cloud_prompt.yaml")});
    create_voice();
    peer = std::make_shared<rclcpp::Node>("voice_cloud_test_peer");
    control_client = peer->create_client<Control>("/k1muse/voice/intent/control");
    transcript = std::make_shared<IntentPeer>(peer);
    fetch_server = rclcpp_action::create_server<Fetch>(
      peer, "/k1muse/task/fetch_drug",
      [this](const auto &, auto goal) {
        requests.push_back(*goal);drugs.push_back(goal->items.front().drug_name);quantities.push_back(goal->items.front().quantity); return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      }, [](auto) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](auto goal) {
        if (hold_fetch) {held_fetch = goal; return;}
        auto result = std::make_shared<Fetch::Result>(); result->message = "模拟完成"; goal->succeed(result);
      });
    executor.add_node(voice); executor.add_node(peer);
    ASSERT_TRUE(until([&] {return control_client->service_is_ready() &&
      transcript->ready();}));
    auto prepare = std::make_shared<Control::Request>();
    prepare->client_id = "task_manager"; prepare->operation = "prepare_runtime";
    prepare->request_id = "fixture_prepare"; prepare->arguments = IntentJson{{"work_id","fixture_prepare"},
      {"drug_catalog",{{"drugs",k1muse_manager::drug_catalog_json(k1muse_manager::load_drug_catalog(
        std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR)+"/drug_catalog.default.yaml"))},{"error",""}}}}.dump();
    auto prepared = control_client->async_send_request(prepare);
    ASSERT_TRUE(until([&] {return prepared.wait_for(0ms) == std::future_status::ready;}));
    ASSERT_TRUE(prepared.get()->accepted);
    ASSERT_TRUE(until([&] {return state()["completion"].value("status", "") == "acknowledged";}));
  }
  void TearDown() override
  {
    executor.remove_node(voice); executor.remove_node(peer);
    voice.reset(); peer.reset(); control_client.reset(); transcript.reset(); fetch_server.reset();
    std::filesystem::remove_all(dir);
  }
  bool until(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 3000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
      executor.spin_some(); if (condition()) {return true;}
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return condition();
  }
  void spin_for(std::chrono::milliseconds duration)
  {
    until([] {return false;}, duration);
  }
  Control::Response request(const std::string & operation, IntentJson args = IntentJson::object(),
    std::string id = {})
  {
    auto req = std::make_shared<Control::Request>(); req->operation = operation;
    req->request_id = id.empty() ? "request_" + std::to_string(++sequence) : id;
    req->arguments = args.dump();
    auto future = control_client->async_send_request(req);
    EXPECT_TRUE(until([&] {return future.wait_for(0ms) == std::future_status::ready;}));
    if (future.wait_for(0ms) != std::future_status::ready) {return Control::Response();}
    return *future.get();
  }
  IntentJson state() {return IntentJson::parse(request("get_config").result)["state"];}
  void say(const std::string & text)
  {
    std_msgs::msg::String msg; msg.data = text; transcript->submit(msg); spin_for(30ms);
  }
  void create_voice()
  {
    voice = make_voice_command_node(options, [mock = cloud](const CloudJob & job,
        const std::atomic_bool & canceled) {return mock->call(job, canceled);},
      [this](const std::string & work,const IntentJson & catalog) {restart_requested = true; restart_work = work; restart_catalog=catalog;},
      std::exchange(restart_work, {}),restart_catalog);
  }
  void rebuild()
  {
    executor.remove_node(voice); voice.reset();
    create_voice(); executor.add_node(voice); restart_requested = false;
    ASSERT_TRUE(until([&] {return control_client->service_is_ready();}));
  }
  Control::Response save(const std::string &op, const IntentJson &args, const std::string & = "")
  {
    // Simulate the external file writer. The ROS runtime has no save endpoint.
    Control::Response response;
    VoiceStartupConfig startup(dir+"/voice_intent.yaml");
    VoiceCloudConfig config(dir+"/cloud_api.yaml",dir+"/cloud_prompt.yaml");
    if(op=="set_mode") startup.save_mode(args.at("mode"));
    else if(op=="set_cloud_enabled") startup.save_mode(args.at("enabled").get<bool>()?"cloud":"rules");
    else if(op=="save_cloud_prompt") config.save_prompt(args);
    else config.save_api(args);
    response.accepted=true;return response;
  }
  void enable()
  {
    ASSERT_TRUE(save("set_mode", {{"mode", "cloud"}}).accepted);
    EXPECT_EQ(state()["mode"], "rules");
    EXPECT_EQ(cloud->count(), 0);
    ASSERT_TRUE(request("restart_node").accepted); EXPECT_TRUE(restart_requested);
    rebuild();
    ASSERT_TRUE(until([&] {
      const auto value=state();
      return value["mode"]=="cloud" && !value["http_busy"].get<bool>() &&
        value["completion"].value("status","")=="acknowledged";
    }));
  }
  rclcpp::NodeOptions options;
  bool restart_requested{false};
  std::string restart_work;
  IntentJson restart_catalog;
  std::string dir;
  std::shared_ptr<MockCloud> cloud;
  std::shared_ptr<rclcpp::Node> voice, peer;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Client<Control>::SharedPtr control_client;
  std::shared_ptr<IntentPeer> transcript;
  rclcpp_action::Server<Fetch>::SharedPtr fetch_server;
  std::vector<std::string> drugs;
  std::vector<Fetch::Goal> requests;
  std::vector<unsigned> quantities;
  bool hold_fetch{false};
  std::shared_ptr<rclcpp_action::ServerGoalHandle<Fetch>> held_fetch;
  int sequence{0};
};

TEST_F(CloudNodeTest, PrescriptionUsesOneManagerRequestInRulesCloudAndLocal)
{
  int claims=0;
  auto manager=peer->create_service<Control>("/k1muse/task/control",
    [&](Control::Request::SharedPtr req,Control::Response::SharedPtr res) {
      ++claims;
      EXPECT_EQ(req->operation,"prescription_claim");
      EXPECT_EQ(IntentJson::parse(req->arguments),
        (IntentJson{{"order_no","0123"},{"phone_tail","0086"}}));
      res->accepted=true;
      res->result=R"({"task_id":"same-order","status":"claiming"})";
    });
  const auto verify=[&](const std::string & utterance, int model_calls=0) {
    const auto calls=cloud->count();
    const auto previous=claims;
    say(utterance);
    ASSERT_TRUE(until([&] {
      return claims==previous+1 && transcript->idle() &&
        state()["last_intent"].value("task_id","")=="same-order";
    }));
    EXPECT_EQ(cloud->count(),calls+model_calls);
    EXPECT_TRUE(requests.empty());
  };
  verify("领取药单 0123，手机尾号 0086");
  enable();
  const auto calls=cloud->count();
  {std::lock_guard<std::mutex> lock(cloud->mutex);cloud->content=R"({"unknown":0})";}
  say("领取药单0123，手机尾号86");
  ASSERT_TRUE(until([&]{return transcript->idle() && state()["last_error"]["code"]=="unknown";}));
  EXPECT_EQ(claims,1);
  EXPECT_EQ(cloud->count(),calls+1);
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->content=R"({"prescription_claim":{"order_no":"0123","phone_tail":"0086"}})";}
  verify("领取药单号是0123，我的手机尾号是0086",1);
  verify("我尾号0086，请帮我取0123号药单",1);
  verify("领取药单 零一二三，手机尾号 〇零八六。");

  const auto config_dir=std::filesystem::path(K1MUSE_MANAGER_TEST_CONFIG_DIR)/"../../k1muse_voice/config";
  auto overrides=options.parameter_overrides();
  overrides.emplace_back("local_config_file",(config_dir/"local_llm.default.yaml").string());
  overrides.emplace_back("local_prompt_file",(config_dir/"local_prompt.default.yaml").string());
  options.parameter_overrides(overrides);
  ASSERT_TRUE(save("set_mode",{{"mode","local"}}).accepted);
  ASSERT_TRUE(request("restart_node").accepted);
  rebuild();
  ASSERT_TRUE(until([&] {
    const auto value=state();
    return value["mode"]=="local" && value["local"]["status"]=="ready" &&
      value["completion"].value("status","")=="acknowledged";
  }));
  verify("领取药单 0123 手机尾号 0086");
}

TEST_F(CloudNodeTest, NewCatalogAliasesReachBusinessAndRestartKeepsTheLoadedSnapshot)
{
  executor.remove_node(voice);voice.reset();
  const IntentJson selected={{"drugs",{{{"name","新药甲"},{"aliases",{"甲药"}}}}},{"error",""}};
  restart_catalog=selected;create_voice();executor.add_node(voice);
  enable();
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->content=R"({"fetch":[["甲药",1]]})";}
  say("帮我拿甲药");
  ASSERT_TRUE(until([&]{return drugs.size()==1 && transcript->idle() && !state()["business_busy"].get<bool>();}));
  EXPECT_EQ(drugs.front(),"新药甲");
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    const auto & prompt=cloud->jobs.back().system_prompt;
    EXPECT_EQ(prompt.find("新药甲"),std::string::npos);
    EXPECT_EQ(prompt.find("甲药"),std::string::npos);
    EXPECT_EQ(cloud->jobs.back().text,"帮我拿甲药");
    EXPECT_EQ(prompt.find("酒精"),std::string::npos);}
  // A newer disk directory is not the manager's running snapshot.
  std::ofstream(dir+"/drug_catalog.yaml")<<"drugs: [{name: 新药乙}]\n";
  ASSERT_TRUE(request("restart_node").accepted);rebuild();
  ASSERT_TRUE(until([&]{return state()["mode"]=="cloud" && !state()["http_busy"].get<bool>();}));
  EXPECT_EQ(IntentJson::parse(request("get_config").result)["drug_catalog"],selected);
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->content=R"({"fetch":[["酒精",1]]})";}
  say("帮我拿酒精");
  ASSERT_TRUE(until([&]{return transcript->idle() && !state()["http_busy"].get<bool>();}));
  EXPECT_EQ(drugs.size(),1u);
  EXPECT_EQ(state()["last_error"]["code"],"unsupported_drug");
  ASSERT_TRUE(save("set_mode",{{"mode","rules"}}).accepted);
  ASSERT_TRUE(request("restart_node").accepted);rebuild();
  ASSERT_TRUE(until([&]{const auto value=state();return value["mode"]=="rules" &&
    !value["preparing"].get<bool>() && value["completion"].value("status","")=="acknowledged";}));
  say("帮我拿甲药");
  ASSERT_TRUE(until([&]{return drugs.size()==2;}));
  EXPECT_EQ(drugs.back(),"新药甲");
}

TEST_F(CloudNodeTest, DefaultsProbeAndNaturalRequestUseSameBusinessEntry)
{
  auto value = state();
  EXPECT_EQ(value["mode"], "rules"); EXPECT_FALSE(value["cloud_enabled"].get<bool>());
  EXPECT_EQ(value["inference"]["phase"], "unavailable");
  EXPECT_FALSE(value["inference"]["input_enabled"].get<bool>());
  EXPECT_FALSE(value["inference"]["restart_allowed"].get<bool>());
  EXPECT_TRUE(value["last_intent"].is_null()); EXPECT_EQ(cloud->count(), 0);
  EXPECT_FALSE(request("set_mode", {{"mode", "local"}}).accepted);
  enable(); EXPECT_TRUE(drugs.empty()); EXPECT_TRUE(state()["last_intent"].is_null());
  say("请把酒精拿给我");
  ASSERT_TRUE(until([&] {return drugs.size() == 1;}));
  EXPECT_EQ(drugs[0], "酒精");
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  EXPECT_EQ(state()["last_intent"]["fetch"][0][0], "酒精");
  const auto completed = state();
  EXPECT_EQ(completed["last_intent_backend"], "cloud");
  EXPECT_TRUE(completed["last_intent_duration_ms"].is_number());
  ASSERT_TRUE(until([&] {return !state()["business_busy"].get<bool>();}));
  {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->delay_ms = 50;}
  ASSERT_TRUE(request("check_cloud").accepted);
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  const auto probed = state();
  EXPECT_EQ(probed["last_request"]["kind"], "probe");
  EXPECT_EQ(probed["last_intent"], completed["last_intent"]);
  EXPECT_EQ(probed["last_intent_backend"], completed["last_intent_backend"]);
  EXPECT_EQ(probed["last_intent_duration_ms"], completed["last_intent_duration_ms"]);
  EXPECT_NE(probed["last_duration_ms"], completed["last_intent_duration_ms"]);
  auto config = IntentJson::parse(request("get_config").result);
  EXPECT_FALSE(config["cloud"].contains("api_key"));
  EXPECT_TRUE(config["cloud"]["api_key_set"].get<bool>());
}

TEST_F(CloudNodeTest, CloudFailuresKeepCloudForTheNextTranscript)
{
  enable();
  const auto count = cloud->count();
  {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->http_status = 401;}
  say("帮我拿酒精");
  ASSERT_TRUE(until([&] {return state()["last_error"]["code"] == "http_error";}));
  auto value = state();
  EXPECT_EQ(value["mode"], "cloud");
  EXPECT_EQ(value["api_status"], "unavailable");
  EXPECT_TRUE(value["cloud_enabled"].get<bool>());
  EXPECT_EQ(value["last_error"]["message"], "HTTP 401");
  EXPECT_EQ(value["last_intent_backend"], "cloud");
  EXPECT_TRUE(value["last_intent_duration_ms"].is_number());
  EXPECT_TRUE(requests.empty());

  {
    std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->http_status = 200;
    cloud->content = R"({"fetch":[["酒精",1],["布洛芬胶囊",1],["感冒灵颗粒",1],["阿莫西林",1]]})";
  }
  say("帮我拿一盒酒精和一盒布洛芬胶囊和一盒感冒灵颗粒和一盒阿莫西林");
  ASSERT_TRUE(until([&] {return state()["last_error"]["code"] == "invalid_intent_format";}));
  EXPECT_EQ(state()["mode"], "cloud");
  EXPECT_TRUE(requests.empty());

  {
    std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->content = R"({"fetch":[["酒精",1],["布洛芬胶囊",1],["感冒灵颗粒",1]]})";
  }
  say("帮我拿一盒酒精和一盒布洛芬胶囊和一盒感冒灵颗粒");
  ASSERT_TRUE(until([&] {return requests.size() == 1;}));
  EXPECT_EQ(requests.front().items.size(), 3U);
  EXPECT_EQ(state()["api_status"], "available");
  EXPECT_EQ(cloud->count(), count + 3);
}

TEST_F(CloudNodeTest, SemanticRejectionDoesNotFallbackOrMarkApiUnavailable)
{
  enable();
  for (const auto * content : {
      R"({"fetch":[["酒精",4]]})",
      R"({"fetch":[["青霉素",1]]})",
      R"({"unknown":0})",
      R"({"survey":""})"})
  {
    {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->content = content;}
    say(std::string(content).find(",4]]")!=std::string::npos?"帮我拿4盒酒精":"帮我拿酒精");
    ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
    EXPECT_EQ(state()["api_status"], "available"); EXPECT_EQ(state()["mode"], "cloud");
    EXPECT_TRUE(drugs.empty());
  }
}

TEST_F(CloudNodeTest, FetchQuantityUsesTheCloudItemInsteadOfWholeSentenceOverride)
{
  {std::lock_guard<std::mutex> lock(cloud->mutex);cloud->content=R"({"fetch":[["酒精",3]]})";}
  enable();say("帮我拿3个酒精");
  ASSERT_TRUE(until([&] {return drugs.size()==1 && !state()["business_busy"].get<bool>();}));
  ASSERT_EQ(quantities.size(),1u);EXPECT_EQ(quantities.front(),3u);
  EXPECT_EQ(state()["last_intent"]["fetch"][0][1],3);
}

TEST_F(CloudNodeTest, MultipleMedicinesUseCorrectedModelNamesInOneGoal)
{
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->content=R"({"fetch":[["酒精",2],["感冒灵颗粒",1]]})";}
  enable();say("帮我拿两个酒精和一个感冒灵颗粒");
  ASSERT_TRUE(until([&] {return requests.size()==1 && !state()["business_busy"].get<bool>();}));
  ASSERT_EQ(requests[0].items.size(),2u);
  EXPECT_EQ(requests[0].items[0].drug_name,"酒精");EXPECT_EQ(requests[0].items[0].quantity,2);
  EXPECT_EQ(requests[0].items[1].drug_name,"感冒灵颗粒");EXPECT_EQ(requests[0].items[1].quantity,1);
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->content=R"({"fetch":[["酒精",1],["布洛芬胶囊",1]]})";}
  say("帮我拿一盒酒精，和一盒部洛芬胶囊。");
  ASSERT_TRUE(until([&] {return requests.size()==2 && !state()["business_busy"].get<bool>();}));
  ASSERT_EQ(requests[1].items.size(),2u);
  EXPECT_EQ(requests[1].items[0].drug_name,"酒精");EXPECT_EQ(requests[1].items[0].quantity,1);
  EXPECT_EQ(requests[1].items[1].drug_name,"布洛芬胶囊");EXPECT_EQ(requests[1].items[1].quantity,1);
}

TEST_F(CloudNodeTest, LocalUsesTheSameSingleGoalAndRejectsTheEntireInvalidList)
{
  const auto config_dir = std::filesystem::path(K1MUSE_MANAGER_TEST_CONFIG_DIR) /
    "../../k1muse_voice/config";
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("local_config_file", (config_dir / "local_llm.default.yaml").string());
  overrides.emplace_back("local_prompt_file", (config_dir / "local_prompt.default.yaml").string());
  options.parameter_overrides(overrides);
  ASSERT_TRUE(save("set_mode", {{"mode", "local"}}).accepted);
  ASSERT_TRUE(request("restart_node").accepted);
  ASSERT_TRUE(restart_requested);
  rebuild();
  ASSERT_TRUE(until([&] {
    const auto value = state();
    return value["mode"] == "local" && value["local"]["status"] == "ready" &&
      value["completion"].value("status", "") == "acknowledged";
  }));
  EXPECT_TRUE(requests.empty());

  const auto submit = [&](const std::string & text, const std::string & output) {
    {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->content = output;}
    const auto previous = cloud->count();
    say(text);
    ASSERT_TRUE(until([&] {
      const auto value = state();
      return cloud->count() > previous && transcript->idle() &&
        !value["http_busy"].get<bool>() && !value["business_busy"].get<bool>();
    }));
    EXPECT_EQ(cloud->count(), previous + 1);
    EXPECT_EQ(state()["last_intent_backend"], "local");
  };
  submit("帮我拿两盒酒精和一盒部洛芬胶囊",
    R"({"fetch":[["酒精",2],["布洛芬胶囊",1]]})");
  ASSERT_EQ(requests.size(), 1u);
  ASSERT_EQ(requests.front().items.size(), 2u);
  EXPECT_EQ(requests.front().items[0].drug_name, "酒精");
  EXPECT_EQ(requests.front().items[0].quantity, 2u);
  EXPECT_EQ(requests.front().items[1].drug_name, "布洛芬胶囊");
  EXPECT_EQ(requests.front().items[1].quantity, 1u);

  submit("帮我拿两盒酒精和两盒布洛芬胶囊",
    R"({"fetch":[["酒精",2],["布洛芬胶囊",2]]})");
  EXPECT_EQ(state()["last_error"]["code"], "unsupported_quantity");
  submit("帮我拿一盒酒精和一盒青霉素", R"({"fetch":[["酒精",1],["青霉素",1]]})");
  EXPECT_EQ(state()["last_error"]["code"], "unsupported_drug");
  EXPECT_EQ(state()["mode"], "local");
  EXPECT_EQ(requests.size(), 1u);
}

TEST_F(CloudNodeTest, SavingModeDuringInferenceKeepsCurrentRequestAndAppliesOnRestart)
{
  enable();
  {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->delay_ms = 150;}
  say("帮我拿酒精");
  EXPECT_TRUE(save("set_mode", {{"mode", "rules"}}).accepted);
  auto saved = state(); EXPECT_EQ(saved["mode"], "cloud");
  EXPECT_EQ(saved["startup_mode"], "cloud");
  EXPECT_EQ(VoiceStartupConfig(dir+"/voice_intent.yaml").mode,"rules");
  ASSERT_TRUE(until([&] {return drugs.size() == 1 && !state()["business_busy"].get<bool>();}));
  const auto old_instance = state()["instance_id"];
  ASSERT_TRUE(request("restart_node").accepted); rebuild();
  EXPECT_NE(state()["instance_id"], old_instance);
  EXPECT_EQ(state()["mode"], "rules"); EXPECT_FALSE(state()["restart_required"].get<bool>());
}

TEST_F(CloudNodeTest, StartupOverrideKeepsSavedModeAndSurvivesCommandRestart)
{
  auto values=options.parameter_overrides();
  values.emplace_back("startup_mode_override",std::string("cloud"));
  options.parameter_overrides(values);rebuild();
  auto value=state();
  EXPECT_EQ(value["startup_mode"],"rules");
  EXPECT_EQ(value["startup_mode_override"],"cloud");
  EXPECT_EQ(value["active_startup_mode"],"cloud");
  EXPECT_FALSE(value["restart_required"].get<bool>());
  EXPECT_EQ(VoiceStartupConfig(dir+"/voice_intent.yaml").mode,"rules");
  ASSERT_TRUE(save("set_mode",{{"mode","rules"}}).accepted);
  EXPECT_FALSE(state()["restart_required"].get<bool>());
  ASSERT_TRUE(save("save_cloud_prompt",{{"system_prompt","CLI override prompt"}}).accepted);
  EXPECT_FALSE(state()["restart_required"].get<bool>());
  ASSERT_TRUE(request("restart_node").accepted);rebuild();
  ASSERT_TRUE(until([&]{return state()["mode"]=="cloud";}));
  EXPECT_EQ(state()["startup_mode"],"rules");
  EXPECT_EQ(state()["active_startup_mode"],"cloud");
  EXPECT_FALSE(state()["restart_required"].get<bool>());
  EXPECT_EQ(VoiceStartupConfig(dir+"/voice_intent.yaml").mode,"rules");
  // Removing the launch override restores the original saved rules mode.
  values.back()=rclcpp::Parameter("startup_mode_override",std::string(""));
  options.parameter_overrides(values);rebuild();
  EXPECT_EQ(state()["active_startup_mode"],"rules");
  EXPECT_EQ(state()["startup_mode_override"],"");
}

TEST_F(CloudNodeTest, SavingPromptPreservesActiveSnapshotAndStaleProbeCannotMarkNewConfig)
{
  enable();
  {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->delay_ms = 150;}
  say("帮我拿酒精");
  auto saved = save("save_cloud_prompt", {{"system_prompt", "新提示词只输出 JSON"}}, "save-once");
  ASSERT_TRUE(saved.accepted);
  const auto revision = state()["config_revision"];
  EXPECT_TRUE(save("save_cloud_prompt", {{"system_prompt", "新提示词只输出 JSON"}}, "save-once").accepted);
  EXPECT_EQ(state()["config_revision"], revision);
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  EXPECT_EQ(drugs.size(), 1U); EXPECT_EQ(state()["api_status"], "available");
  say("帮我拿酒精");
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    EXPECT_EQ(cloud->jobs.back().system_prompt.find("新提示词只输出 JSON"), std::string::npos);}
  ASSERT_TRUE(request("check_cloud").accepted);
  ASSERT_TRUE(save("save_cloud_prompt", {{"system_prompt", "又一份已保存提示"}}).accepted);
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  // The runtime result still describes the checked snapshot. The web clears its
  // check display on a later save; a subsequent check must read the new file.
  EXPECT_EQ(state()["mode"], "cloud");
  ASSERT_TRUE(request("check_cloud").accepted);
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    EXPECT_NE(cloud->jobs.back().system_prompt.find("又一份已保存提示"), std::string::npos);}
  EXPECT_EQ(VoiceCloudConfig(dir + "/cloud_api.yaml", dir + "/cloud_prompt.yaml").prompt,
    "又一份已保存提示");
}

TEST_F(CloudNodeTest, BusyVoiceIsDroppedAndSavingOffDoesNotCancelActiveSentence)
{
  enable();
  {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->delay_ms = 150;}
  say("帮我拿酒精"); say("取消任务");
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>() &&
    !state()["business_busy"].get<bool>() && transcript->idle();}));
  EXPECT_EQ(drugs.size(), 1U);
  say("帮我拿酒精");
  EXPECT_TRUE(save("set_cloud_enabled", {{"enabled", false}}).accepted);
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  EXPECT_EQ(drugs.size(), 2U); EXPECT_EQ(state()["mode"], "cloud");
  EXPECT_EQ(VoiceStartupConfig(dir+"/voice_intent.yaml").mode,"rules");
}

TEST_F(CloudNodeTest, PreviewWhileDisabledUsesSavedConfigWithoutEnablingOrDispatch)
{
  EXPECT_TRUE(request("check_cloud").accepted);
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  EXPECT_EQ(state()["api_status"], "available"); EXPECT_EQ(state()["mode"], "rules");
  EXPECT_FALSE(state()["cloud_enabled"].get<bool>()); EXPECT_TRUE(drugs.empty());
  EXPECT_EQ(cloud->count(), 1);
}

TEST_F(CloudNodeTest, ClearingSavedKeyPreservesActiveCredentialUntilRestart)
{
  enable();
  auto fields = CloudConfig{}.public_json(); fields.erase("api_key_set"); fields["api_key"] = "";
  ASSERT_TRUE(save("save_cloud_config", fields).accepted);
  EXPECT_FALSE(VoiceCloudConfig(dir+"/cloud_api.yaml",dir+"/cloud_prompt.yaml").ready());
  EXPECT_TRUE(state()["api_key_set"].get<bool>());
  say("帮我拿酒精"); ASSERT_TRUE(until([&] {return drugs.size() == 1;}));
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    EXPECT_EQ(cloud->jobs.back().config.api_key, "test-key-not-a-real-credential");}
  ASSERT_TRUE(until([&] {return !state()["business_busy"].get<bool>();}));
  rebuild(); EXPECT_EQ(state()["mode"], "rules"); EXPECT_FALSE(state()["cloud_enabled"].get<bool>());
}

TEST_F(CloudNodeTest, RestartRetiresCurrentIntentBeforeRebuilding)
{
  enable();
  {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->delay_ms = 150;}
  say("帮我拿酒精");
  auto response = request("restart_node");
  EXPECT_TRUE(response.accepted); EXPECT_TRUE(restart_requested);
  rebuild(); ASSERT_TRUE(until([&] {return state()["mode"] == "cloud";}));
  EXPECT_EQ(drugs.size(), 0U);
}

TEST_F(CloudNodeTest, BusinessGoalBlocksRestartButAllowsSaving)
{
  hold_fetch = true; say("帮我拿酒精");
  ASSERT_TRUE(until([&] {return static_cast<bool>(held_fetch);}));
  EXPECT_TRUE(state()["business_busy"].get<bool>());
  auto rejected = request("restart_node"); EXPECT_FALSE(rejected.accepted);
  EXPECT_EQ(rejected.error, "business_rejected"); EXPECT_FALSE(restart_requested);
  EXPECT_TRUE(save("set_mode", {{"mode", "cloud"}}).accepted);
  held_fetch->succeed(std::make_shared<Fetch::Result>());
  ASSERT_TRUE(until([&] {return !state()["business_busy"].get<bool>();}));
  EXPECT_TRUE(request("restart_node").accepted); EXPECT_TRUE(restart_requested);
}

TEST_F(CloudNodeTest, InvalidModelOutputDoesNotDispatchTheRuleCommand)
{
  enable();
  {std::lock_guard<std::mutex> lock(cloud->mutex); cloud->content = "非法 JSON";}
  say("帮我拿酒精");
  ASSERT_TRUE(until([&] {return state()["last_error"]["code"] == "invalid_intent_format";}));
  EXPECT_EQ(state()["api_status"], "unavailable");
  EXPECT_EQ(state()["mode"], "cloud");
  EXPECT_TRUE(requests.empty());
}

TEST_F(CloudNodeTest, SurveyValidatesCorrectedModelNameAgainstCatalog)
{
  using Survey=k1muse_interfaces::action::SurveyWarehouse;
  std::vector<std::string> selected;
  auto server=rclcpp_action::create_server<Survey>(peer,"/k1muse/task/survey",
    [&](const auto &,std::shared_ptr<const Survey::Goal> goal) {
      selected.push_back(goal->drug_name);return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },[](auto){return rclcpp_action::CancelResponse::ACCEPT;},
    [](auto handle){handle->succeed(std::make_shared<Survey::Result>());});
  auto probe=rclcpp_action::create_client<Survey>(peer,"/k1muse/task/survey");
  ASSERT_TRUE(until([&]{return probe->action_server_is_ready();}));enable();
  const auto dispatch=[&](const std::string & text,const std::string & output) {
    {std::lock_guard<std::mutex> lock(cloud->mutex);cloud->content=output;}
    const auto previous=cloud->count();say(text);
    EXPECT_TRUE(until([&]{return cloud->count()>previous && transcript->idle() &&
      !state()["business_busy"].get<bool>() && state()["last_request"]["status"]=="succeeded";}));
  };
  dispatch("记录酒精的数量",R"({"survey":"酒精"})");
  dispatch("熟悉仓库",R"({"survey":""})");
  EXPECT_EQ(selected,(std::vector<std::string>{"酒精",""}));
  dispatch("记录部洛芬胶囊的数量",R"({"survey":"布洛芬胶囊"})");
  EXPECT_EQ(selected,(std::vector<std::string>{"酒精","","布洛芬胶囊"}));
  dispatch("记录青霉素的数量",R"({"survey":"青霉素"})");
  EXPECT_EQ(selected.size(),3u);EXPECT_EQ(state()["last_error"]["code"],"unsupported_drug");
  EXPECT_TRUE(drugs.empty());
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    EXPECT_EQ(cloud->jobs.back().system_prompt,"测试基础提示词");
    EXPECT_EQ(cloud->jobs.back().system_prompt.find("酒精"),std::string::npos);}
}

TEST_F(CloudNodeTest, UnexpectedProbeOutputNeverDispatchesBusiness)
{
  enable();
  {std::lock_guard<std::mutex> lock(cloud->mutex);
    cloud->probe_content = R"({"fetch":[["酒精",1]]})";}
  ASSERT_TRUE(request("check_cloud").accepted);
  ASSERT_TRUE(until([&] {return !state()["http_busy"].get<bool>();}));
  EXPECT_TRUE(drugs.empty()); EXPECT_TRUE(state()["last_intent"].is_null());
  EXPECT_EQ(state()["last_error"]["code"], "test_output_mismatch");
  EXPECT_TRUE(state()["cloud_enabled"].get<bool>());
  EXPECT_EQ(state()["mode"], "cloud");
}
}  // namespace
