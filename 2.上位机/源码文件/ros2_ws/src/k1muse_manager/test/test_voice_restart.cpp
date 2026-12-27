#include <gtest/gtest.h>

// Exercise the actual executable loop, including its service-response boundary.
#define main voice_entry_main
#include "../src/voice_command_main.cpp"
#undef main

#include <k1muse_interfaces/srv/web_request.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <thread>
#include <unistd.h>

using namespace std::chrono_literals;
using Json = k1muse_manager::IntentJson;
using Control = k1muse_interfaces::srv::WebRequest;

TEST(VoiceRestart, ActualEntryRepliesThenRebuildsAndLoadsSavedConfiguration)
{
  const auto * artifacts = std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
  std::string dir = std::string(artifacts ? artifacts : "/tmp") + "/restart-entry-XXXXXX";
  ASSERT_NE(::mkdtemp(dir.data()), nullptr);
  std::ofstream(dir + "/voice_intent.default.yaml") << "startup_mode: rules\n";
  k1muse_manager::VoiceCloudConfig config(dir + "/cloud_api.yaml", dir + "/cloud_prompt.yaml");
  auto fields = k1muse_manager::CloudConfig{}.public_json(); fields.erase("api_key_set");
  fields["api_key"] = "isolated-dummy-key"; fields["base_url"] = "https://127.0.0.1:9449";
  fields["connect_timeout_ms"] = 1000; fields["request_timeout_ms"] = 1500;
  config.save_api(fields); config.save_prompt({{"system_prompt", "初始提示词"}});
  std::vector<std::string> args{"voice_command", "--ros-args", "-p", "address_word:=小赛",
    "-p", "navigate_word:=去", "-p", "cancel_navigation_word:=取消导航", "-p",
    "intent_config_file:=" + dir + "/voice_intent.yaml", "-p",
    "cloud_config_file:=" + dir + "/cloud_api.yaml", "-p",
    "cloud_prompt_file:=" + dir + "/cloud_prompt.yaml"};
  std::vector<char *> argv; for (auto & arg : args) {argv.push_back(arg.data());}
  argv.push_back(nullptr);
  int exit_code = -1;
  std::thread entry([&] {exit_code = voice_entry_main(static_cast<int>(args.size()), argv.data());});
  struct Cleanup
  {
    std::thread & thread;
    std::string dir;
    ~Cleanup() {rclcpp::shutdown(); if (thread.joinable()) {thread.join();} std::filesystem::remove_all(dir);}
  } cleanup{entry, dir};
  for (int n = 0; n < 500 && !rclcpp::ok(); ++n) {std::this_thread::sleep_for(2ms);}
  ASSERT_TRUE(rclcpp::ok());
  auto peer = std::make_shared<rclcpp::Node>("restart_entry_peer");
  auto permits = peer->create_service<Control>("/k1muse/task/inference/control",
    [](Control::Request::SharedPtr request, Control::Response::SharedPtr response) {
      response->operation_id = request->request_id;
      response->accepted = true;
      response->result = request->operation == "acquire" ? "{\"granted\":true}" :
        "{\"status\":\"succeeded\"}";
    });
  auto client = peer->create_client<Control>("/k1muse/voice/intent/control");
  std::string observed_instance;
  auto sub = peer->create_subscription<std_msgs::msg::String>("/k1muse/voice/intent/status",
    rclcpp::QoS(1).reliable().transient_local(), [&](std_msgs::msg::String::ConstSharedPtr msg) {
      observed_instance = Json::parse(msg->data).at("instance_id");
    });
  rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(peer);
  auto until = [&](const std::function<bool()> & predicate) {
      const auto end = std::chrono::steady_clock::now() + 5s;
      while (std::chrono::steady_clock::now() < end) {
        executor.spin_some(); if (predicate()) {return true;}
        std::this_thread::sleep_for(2ms);
      }
      return false;
    };
  ASSERT_TRUE(until([&] {return client->service_is_ready() && !observed_instance.empty();}));
  int sequence = 0;
  auto request = [&](const std::string & op, Json arguments = Json::object()) {
      auto req = std::make_shared<Control::Request>(); req->operation = op;
      req->arguments = arguments.dump(); req->request_id = "entry_" + std::to_string(++sequence);
      auto future = client->async_send_request(req);
      EXPECT_TRUE(until([&] {return future.wait_for(0ms) == std::future_status::ready;}));
      if (future.wait_for(0ms) != std::future_status::ready) {return Json::object();}
      auto reply = future.get(); EXPECT_TRUE(reply->accepted) << reply->error;
      return Json::parse(reply->result);
    };
  auto initial = request("get_config"); ASSERT_TRUE(initial.contains("state"));
  auto old = initial["state"]["instance_id"];
  EXPECT_EQ(initial["state"]["mode"], "rules");
  k1muse_manager::VoiceStartupConfig(dir+"/voice_intent.yaml").save_mode("cloud");
  EXPECT_EQ(request("get_config")["state"]["mode"], "rules");
  EXPECT_EQ(request("restart_node")["status"], "running");
  ASSERT_TRUE(until([&] {return observed_instance != old;}));
  ASSERT_TRUE(until([&] {return !request("get_config")["state"].value("http_busy", true);}));
  auto restarted = request("get_config");
  EXPECT_EQ(restarted["state"]["startup_mode"], "cloud");
  EXPECT_EQ(restarted["state"]["mode"], "rules");  // Closed local port: explicit startup failure.
  EXPECT_FALSE(restarted["state"]["restart_required"].get<bool>());
  std::ofstream(dir + "/cloud_prompt.yaml") << "system_prompt: 手工修改仅重启读取\n";
  EXPECT_EQ(request("get_config")["system_prompt"], "初始提示词");
  old = observed_instance;
  EXPECT_EQ(request("restart_node")["status"], "running");
  ASSERT_TRUE(until([&] {return observed_instance != old;}));
  EXPECT_EQ(request("get_config")["system_prompt"], "手工修改仅重启读取");
  rclcpp::shutdown(); entry.join(); EXPECT_EQ(exit_code, 0);
  // Cleanup only joins when a fatal assertion exits early.
}
