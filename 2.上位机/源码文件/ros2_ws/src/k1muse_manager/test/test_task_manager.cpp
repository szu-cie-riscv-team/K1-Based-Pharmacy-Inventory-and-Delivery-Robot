#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <k1muse_interfaces/action/navigate_to_task.hpp>
#include <k1muse_interfaces/srv/web_request.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include "k1muse_manager/task_manager_node.hpp"

namespace
{
using Task = k1muse_interfaces::action::NavigateToTask;
using Nav = nav2_msgs::action::NavigateToPose;
using Control = k1muse_interfaces::srv::WebRequest;
using Json = nlohmann::json;
using TaskHandle = rclcpp_action::ClientGoalHandle<Task>;
using NavHandle = rclcpp_action::ServerGoalHandle<Nav>;

class TaskManagerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    peer = std::make_shared<rclcpp::Node>("navigation_peer");
    gate = peer->create_service<Control>("/k1muse/web/navigation/control",
      [this](rclcpp::Service<Control>::SharedPtr service,
        std::shared_ptr<rmw_request_id_t> header, Control::Request::SharedPtr req) {
        if (req->operation == "set_navigation_compute") {
          const auto state = Json::parse(req->arguments).at("state").get<std::string>();
          compute_events.push_back(state);
          if ((state == "active" && hold_resume) || (state == "parked" && hold_pause)) {
            held_compute = header; return;
          }
          Control::Response reply; reply.accepted = !reject_compute;
          reply.error = reject_compute ? "Nav2 computation transition failed" : "";
          service->send_response(*header,reply); return;
        }
        events.push_back(Json::parse(req->arguments));
        if (hold_start && events.back().at("state") == "starting") {
          held_service = service; held_header = header; return;
        }
        Control::Response res; res.accepted = true; service->send_response(*header, res);
      });
    nav = rclcpp_action::create_server<Nav>(peer, "/navigate_to_pose",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Nav::Goal> goal) {
        received.push_back(*goal); return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<NavHandle>) {
        canceled = true; return reject_cancel ? rclcpp_action::CancelResponse::REJECT :
          rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<NavHandle> handle) {nav_goal = handle;});
    manager = k1muse_manager::make_task_manager_node();
    client = rclcpp_action::create_client<Task>(peer, "/k1muse/task/navigate");
    control = peer->create_client<Control>("/k1muse/task/navigation/control");
    executor.add_node(peer); executor.add_node(manager);
    ASSERT_TRUE(until([this] {return client->action_server_is_ready() && control->service_is_ready();}));
    auto response = call("get_context");
    instance = Json::parse(response.result).at("manager_instance");
  }
  void TearDown() override
  {
    executor.remove_node(peer); executor.remove_node(manager);
    manager.reset(); nav_goal.reset(); nav.reset(); gate.reset(); client.reset(); control.reset(); peer.reset();
  }
  bool until(const std::function<bool()> & condition)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some(); if (condition()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return condition();
  }
  Control::Response call(const std::string & operation, Json args = Json::object())
  {
    auto req = std::make_shared<Control::Request>(); req->operation = operation; req->arguments = args.dump();
    auto future = control->async_send_request(req);
    EXPECT_EQ(executor.spin_until_future_complete(future, std::chrono::seconds(3)),
      rclcpp::FutureReturnCode::SUCCESS);
    return *future.get();
  }
  void prepare(Json tasks = {{"waypoint", {{"x", 1.0}, {"y", 2.0}, {"yaw", 0.0}}}})
  {
    ASSERT_TRUE(call("suspend", {{"expected_context_id", ""}, {"next_context_id", "ctx"},
      {"web_boot_id", "web"}, {"cancel_navigation", false}}).accepted);
    ASSERT_TRUE(call("configure", {{"manager_instance", instance}, {"context_id", "ctx"},
      {"web_boot_id", "web"}, {"map_id", "map-a"}, {"tasks", tasks}, {"ready", true}}).accepted);
  }
  std::shared_ptr<TaskHandle> send(Task::Goal goal)
  {
    auto future = client->async_send_goal(goal);
    EXPECT_EQ(executor.spin_until_future_complete(future, std::chrono::seconds(3)),
      rclcpp::FutureReturnCode::SUCCESS);
    return future.get();
  }
  Task::Goal named(const std::string & name = "waypoint") {Task::Goal goal; goal.task_name = name; return goal;}
  bool running() const {return !events.empty() && events.back().at("state") == "running";}
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr peer, manager;
  rclcpp_action::Server<Nav>::SharedPtr nav;
  rclcpp_action::Client<Task>::SharedPtr client;
  rclcpp::Client<Control>::SharedPtr control;
  rclcpp::Service<Control>::SharedPtr gate;
  std::shared_ptr<NavHandle> nav_goal;
  std::vector<Nav::Goal> received;
  std::vector<Json> events;
  std::string instance;
  bool canceled{false}, reject_cancel{false};
  bool hold_start{false};
  bool hold_resume{false}, hold_pause{false}, reject_compute{false};
  std::vector<std::string> compute_events;
  std::shared_ptr<rmw_request_id_t> held_compute;
  rclcpp::Service<Control>::SharedPtr held_service;
  std::shared_ptr<rmw_request_id_t> held_header;
};

TEST_F(TaskManagerTest, NearGoalUsesActualPoseAndKeepsRealFailureTerminal)
{
  prepare();auto handle=send(named());ASSERT_TRUE(handle);
  ASSERT_TRUE(until([this]{return nav_goal && running();}));
  auto debug=peer->create_client<Control>("/k1muse/task/control");
  ASSERT_TRUE(until([&]{return debug->service_is_ready();}));
  const auto inspect=[&]() {
      auto request=std::make_shared<Control::Request>();request->operation="inspect";
      auto reply=debug->async_send_request(request);
      EXPECT_EQ(executor.spin_until_future_complete(reply,std::chrono::seconds(3)),rclcpp::FutureReturnCode::SUCCESS);
      return Json::parse(reply.get()->result);
    };
  auto feedback=std::make_shared<Nav::Feedback>();feedback->current_pose.header.frame_id="map";
  feedback->current_pose.header.stamp=peer->now();feedback->current_pose.pose.orientation.w=1;
  feedback->distance_remaining=0;nav_goal->publish_feedback(feedback);
  ASSERT_TRUE(until([&]{return inspect()["navigation"]["has_feedback"].get<bool>();}));
  EXPECT_FALSE(inspect()["navigation"]["near_goal"].get<bool>()); // Zero path length does not mean arrival.
  feedback->current_pose.pose.position.x=1.2;feedback->current_pose.pose.position.y=2;
  feedback->current_pose.pose.orientation.z=std::sin(.2);feedback->current_pose.pose.orientation.w=std::cos(.2);
  feedback->distance_remaining=99;feedback->number_of_recoveries=2;
  nav_goal->publish_feedback(feedback);
  ASSERT_TRUE(until([&]{return inspect()["navigation"]["near_goal"].get<bool>();}));
  auto data=inspect()["navigation"];EXPECT_NEAR(data["xy_error_m"].get<double>(),.2,1e-6);
  EXPECT_TRUE(data["ack_received"].get<bool>());EXPECT_TRUE(data["accepted"].get<bool>());
  EXPECT_GE(data["ack_ms"].get<double>(),0);
  EXPECT_NEAR(data["yaw_error_rad"].get<double>(),-.4,1e-6);EXPECT_EQ(data["recoveries"],2);
  feedback->current_pose.pose.position.x=1.8;nav_goal->publish_feedback(feedback);
  ASSERT_TRUE(until([&]{return inspect()["navigation"]["xy_error_m"].get<double>()>.7;}));
  EXPECT_TRUE(inspect()["navigation"]["near_goal"].get<bool>()); // Entry is latched for diagnosis only.
  auto result=client->async_get_result(handle);nav_goal->abort(std::make_shared<Nav::Result>());
  ASSERT_TRUE(until([&]{return result.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
  data=inspect()["navigation"];EXPECT_EQ(data["terminal_code"],int(rclcpp_action::ResultCode::ABORTED));
  EXPECT_GT(data["feedback_travel_m"].get<double>(),0);
}

TEST_F(TaskManagerTest, NamedGoalAndTerminalUseThreeBoundaryRequests)
{
  prepare(); auto goal = send(named()); ASSERT_NE(goal, nullptr);
  ASSERT_TRUE(until([this] {return running();}));
  ASSERT_EQ(received.size(), 1u);
  EXPECT_DOUBLE_EQ(received[0].pose.pose.position.x, 1.0);
  EXPECT_EQ(send(named()), nullptr);
  auto result = client->async_get_result(goal);
  nav_goal->succeed(std::make_shared<Nav::Result>());
  ASSERT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_EQ(events.size(), 3u);
  EXPECT_EQ(events[0].at("state"), "starting"); EXPECT_EQ(events[2].at("state"), "succeeded");
  EXPECT_EQ(compute_events,(std::vector<std::string>{"active","parked"}));
}

TEST_F(TaskManagerTest, ResumeMustCompleteBeforeAnyNav2Goal)
{
  prepare(); hold_resume = true;
  auto handle = send(named()); ASSERT_TRUE(handle);
  ASSERT_TRUE(until([this]{return bool(held_compute);}));
  EXPECT_TRUE(received.empty()); EXPECT_TRUE(events.empty());
  Control::Response reply; reply.accepted=true; gate->send_response(*held_compute,reply);
  held_compute.reset(); hold_resume=false;
  ASSERT_TRUE(until([this]{return running();}));
  auto result=client->async_get_result(handle); nav_goal->succeed(std::make_shared<Nav::Result>());
  ASSERT_EQ(executor.spin_until_future_complete(result,std::chrono::seconds(3)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(TaskManagerTest, CancellationDuringResumeDoesNotSendNav2Goal)
{
  prepare(); hold_resume=true; auto handle=send(named()); ASSERT_TRUE(handle);
  ASSERT_TRUE(until([this]{return bool(held_compute);}));
  auto result=client->async_get_result(handle); auto cancel=client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel,std::chrono::seconds(3)),rclcpp::FutureReturnCode::SUCCESS);
  Control::Response reply;reply.accepted=true;gate->send_response(*held_compute,reply);
  ASSERT_EQ(executor.spin_until_future_complete(result,std::chrono::seconds(3)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED); EXPECT_TRUE(received.empty());
}

TEST_F(TaskManagerTest, PauseKeepsSlotUntilItsActualReply)
{
  prepare(); hold_pause=true;auto handle=send(named()); ASSERT_TRUE(handle);
  ASSERT_TRUE(until([this]{return running();}));
  auto result=client->async_get_result(handle);nav_goal->succeed(std::make_shared<Nav::Result>());
  ASSERT_TRUE(until([this]{return bool(held_compute);}));
  EXPECT_EQ(result.wait_for(std::chrono::seconds(0)),std::future_status::timeout);
  EXPECT_EQ(send(named()),nullptr);
  Control::Response reply;reply.accepted=true;gate->send_response(*held_compute,reply);
  ASSERT_EQ(executor.spin_until_future_complete(result,std::chrono::seconds(3)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(compute_events,(std::vector<std::string>{"active","parked"}));
}

TEST_F(TaskManagerTest, ContextChangeDuringResumeNeedsNoNonexistentMotionClose)
{
  prepare();hold_resume=true;auto handle=send(named());ASSERT_TRUE(handle);
  ASSERT_TRUE(until([this]{return bool(held_compute);}));
  auto result=client->async_get_result(handle);
  ASSERT_TRUE(call("suspend",{{"expected_context_id","ctx"},{"next_context_id","next"},
    {"web_boot_id","web"},{"cancel_navigation",true}}).accepted);
  ASSERT_TRUE(until([&]{return handle->get_status()==action_msgs::msg::GoalStatus::STATUS_CANCELING;}));
  Control::Response reply;reply.accepted=true;gate->send_response(*held_compute,reply);
  ASSERT_EQ(executor.spin_until_future_complete(result,std::chrono::seconds(3)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(received.empty());EXPECT_TRUE(events.empty());EXPECT_EQ(compute_events.size(),1u);
}

TEST_F(TaskManagerTest, ResumeFailureAbortsWithoutSendingOrReplayingGoal)
{
  prepare();reject_compute=true;auto handle=send(named());ASSERT_TRUE(handle);
  auto result=client->async_get_result(handle);
  ASSERT_EQ(executor.spin_until_future_complete(result,std::chrono::seconds(3)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(received.empty());EXPECT_EQ(compute_events.size(),1u);EXPECT_EQ(send(named()),nullptr);
}

TEST_F(TaskManagerTest, UnpreparedWrongMapAndUnknownNamesNeverReachNav2)
{
  EXPECT_EQ(send(named()), nullptr); prepare();
  auto wrong = named(); wrong.map_id = "other-map";
  EXPECT_EQ(send(wrong), nullptr); EXPECT_EQ(send(named("missing")), nullptr);
  EXPECT_TRUE(received.empty()); EXPECT_TRUE(events.empty());
}

TEST_F(TaskManagerTest, EmptyPointTableAllowsExplicitPlanarPose)
{
  prepare(Json::object()); Task::Goal goal;
  goal.use_pose = true; goal.map_id = "map-a";
  goal.target_pose.header.frame_id = "map"; goal.target_pose.pose.orientation.w = 1;
  goal.target_pose.pose.position.x = 3;
  auto handle = send(goal); ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(until([this] {return running();}));
  EXPECT_DOUBLE_EQ(received.at(0).pose.pose.position.x, 3);
  auto result = client->async_get_result(handle); nav_goal->succeed(std::make_shared<Nav::Result>());
  EXPECT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
}

TEST_F(TaskManagerTest, CancellationWaitsForActualNav2Terminal)
{
  prepare(); auto handle = send(named()); ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(until([this] {return running();}));
  auto result = client->async_get_result(handle); auto cancel = client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(until([this] {return canceled && events.back().at("state") == "stopping";}));
  EXPECT_EQ(result.wait_for(std::chrono::seconds(0)), std::future_status::timeout);
  EXPECT_EQ(send(named()), nullptr);
  nav_goal->canceled(std::make_shared<Nav::Result>());
  ASSERT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(TaskManagerTest, CancelDuringStartingSendsNoNav2Goal)
{
  prepare(); hold_start = true;
  auto handle = send(named()); ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(until([this] {return static_cast<bool>(held_header);}));
  auto result = client->async_get_result(handle); auto cancel = client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  Control::Response reply; reply.accepted = true;
  held_service->send_response(*held_header, reply);
  ASSERT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(received.empty()); held_service.reset(); held_header.reset();
}

TEST_F(TaskManagerTest, UpdateLosesToActiveGoalAndCancelHoldsAdmissionClosed)
{
  prepare(); auto handle = send(named()); ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(until([this] {return running();}));
  Json update{{"expected_context_id", "ctx"}, {"next_context_id", "next"},
    {"web_boot_id", "web"}, {"cancel_navigation", false}};
  EXPECT_FALSE(call("suspend", update).accepted);
  update["cancel_navigation"] = true;
  ASSERT_TRUE(call("suspend", update).accepted);
  ASSERT_TRUE(until([this] {return canceled && nav_goal->is_canceling();}));
  auto result = client->async_get_result(handle); nav_goal->canceled(std::make_shared<Nav::Result>());
  ASSERT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(send(named()), nullptr);
  EXPECT_FALSE(call("configure", {{"manager_instance", instance}, {"context_id", "ctx"},
    {"web_boot_id", "web"}, {"map_id", "map-a"}, {"tasks", Json::object()}, {"ready", true}}).accepted);
}

TEST_F(TaskManagerTest, RejectedCancelDoesNotReleaseSlotOrFakeCanceledResult)
{
  prepare(); reject_cancel = true;
  auto handle = send(named()); ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(until([this] {return running();}));
  auto result = client->async_get_result(handle); auto cancel = client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(until([this] {return canceled;}));
  EXPECT_EQ(send(named()), nullptr);
  nav_goal->abort(std::make_shared<Nav::Result>());
  ASSERT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
}

TEST_F(TaskManagerTest, RealSuccessWinsARequestToCancel)
{
  prepare(); reject_cancel = true;
  auto handle = send(named()); ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(until([this] {return running();}));
  auto result = client->async_get_result(handle); auto cancel = client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(until([this] {return canceled;}));
  nav_goal->succeed(std::make_shared<Nav::Result>());
  ASSERT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(3)), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}
}  // namespace
