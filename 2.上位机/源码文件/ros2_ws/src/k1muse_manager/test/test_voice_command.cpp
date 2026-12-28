#include "intent_peer.hpp"
#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <action_msgs/srv/cancel_goal.hpp>

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <k1muse_interfaces/action/navigate_to_task.hpp>
#include <k1muse_interfaces/action/fetch_drug.hpp>
#include <k1muse_interfaces/action/survey_warehouse.hpp>

#include "k1muse_manager/voice_command_node.hpp"

namespace
{

using NavigateToTask = k1muse_interfaces::action::NavigateToTask;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<NavigateToTask>;
using FetchDrug = k1muse_interfaces::action::FetchDrug;
using FetchHandle = rclcpp_action::ServerGoalHandle<FetchDrug>;
using Trigger = std_srvs::srv::Trigger;
using k1muse_manager::VoiceCommandType;
using k1muse_manager::VoiceDrug;

const std::vector<VoiceDrug> drugs{
  {"阿莫西林", {}}, {"感冒灵颗粒", {}}, {"布洛芬胶囊", {}}, {"酒精", {}}};

TEST(VoiceCommandParser, MatchesFourCanonicalDrugsAsOneItem)
{
  for (const auto & drug : drugs) {
    for (const auto & prefix : {"帮我拿", "帮我拿一盒"}) {
      const auto command = k1muse_manager::parse_voice_command(
        "  " + std::string(prefix) + drug.name + "。 ", "小赛", "去", "取消导航", drugs);
      EXPECT_EQ(command.type, VoiceCommandType::Fetch);
      EXPECT_EQ(command.drug_name, drug.name);
      EXPECT_TRUE(command.task_name.empty());
    }
  }
}

TEST(VoiceCommandParser, ExtractsQuantityFromCompleteRuleCommands)
{
  for(const auto & entry:std::initializer_list<std::pair<std::string,int>>{
    {"帮我拿酒精",1},{"帮我拿1盒酒精",1},{"帮我拿两盒酒精",2},
    {"帮我拿3个酒精",3},{"帮我拿酒精三盒",3},{"拿4个酒精",4},{"帮我拿五盒酒精",5}}) {
    const auto cmd=k1muse_manager::parse_voice_command(entry.first,"小赛","去","取消导航",drugs);
    EXPECT_EQ(cmd.type,VoiceCommandType::Fetch);EXPECT_EQ(cmd.quantity,entry.second);
  }
  for(const auto text:{"拿0盒酒精","拿257个酒精","拿十三盒酒精", "拿一百三盒酒精",
      "拿-1盒酒精","拿1.2盒酒精","拿几盒酒精","拿1盒和2盒酒精"}) {
    const auto cmd = k1muse_manager::parse_voice_command(
      "帮我" + std::string(text), "小赛", "去", "取消导航", drugs);
    EXPECT_EQ(cmd.type, VoiceCommandType::None) << text;
  }
}

TEST(VoiceCommandParser, UsesExplicitAliasesAndRejectsAmbiguity)
{
  const auto parse = [](const std::string & text, const std::vector<VoiceDrug> & catalog) {
      return k1muse_manager::parse_voice_command(text, "小赛", "去", "取消导航", catalog);
    };
  auto catalog = drugs;
  catalog[1].aliases = {"感冒灵"};
  EXPECT_EQ(parse("帮我拿感冒灵", drugs).type, VoiceCommandType::None);
  const auto command = parse("帮我拿感冒灵", catalog);
  EXPECT_EQ(command.type, VoiceCommandType::Fetch);
  EXPECT_EQ(command.drug_name, "感冒灵颗粒");
  catalog[2].aliases = {"感冒灵"};
  EXPECT_EQ(parse("帮我拿感冒灵", catalog).type, VoiceCommandType::None);
  catalog[2].aliases = {"酒精"};
  EXPECT_EQ(parse("帮我拿酒精", catalog).type, VoiceCommandType::None);
}

TEST(VoiceCommandParser, RejectsUnknownNegativeMultipleAndIncompleteRequests)
{
  for (const auto & text : {
      "帮我拿", "帮我拿一盒", "帮我拿青霉素", "阿莫西林", "我想知道阿莫西林",
      "不要帮我拿酒精", "帮我拿不要酒精", "莫拿阿莫西林。", "帮我拿部洛芬胶囊。",
      "帮我拿257盒阿莫西林", "帮我拿一些酒精",
      "帮我拿阿莫西林和酒精", "帮我拿阿莫西林、酒精", "帮我拿酒精然后去厨房",
      "帮我拿酒精吗", "帮我拿酒精，不要拿了", "小赛帮我拿酒精"})
  {
    SCOPED_TRACE(text);
    EXPECT_EQ(k1muse_manager::parse_voice_command(
        text, "小赛", "去", "取消导航", drugs).type, VoiceCommandType::None);
  }
}

TEST(VoiceCommandParser, SelectsWholeWarehouseOrOneCanonicalDrug)
{
  auto catalog=drugs;catalog[1].aliases={"感冒灵"};
  const auto parse=[&](const std::string & text) {
    return k1muse_manager::parse_voice_command(text,"小赛","去","取消导航",catalog);
  };
  for(const auto text:{"熟悉仓库","帮我熟悉一下仓库","盘点仓库","记录仓库药品数目","统计一下仓库里有多少药"}) {
    const auto c=parse(text);EXPECT_EQ(c.type,VoiceCommandType::Survey)<<text;EXPECT_TRUE(c.drug_name.empty());
  }
  for(const auto text:{"记录感冒灵的数量","统计感冒灵数目","帮我统计一下感冒灵的数量。","盘点感冒灵"}) {
    const auto c=parse(text);EXPECT_EQ(c.type,VoiceCommandType::Survey)<<text;EXPECT_EQ(c.drug_name,"感冒灵颗粒");
  }
  for(const auto text:{"记录青霉素的数量","不要盘点酒精","盘点酒精和阿莫西林","记录酒精的数量然后拿酒精","把酒精数量改成10"}) {
    EXPECT_EQ(parse(text).type,VoiceCommandType::None)<<text;
  }
  catalog[0].aliases={"感冒灵"};EXPECT_EQ(parse("记录感冒灵的数量").type,VoiceCommandType::None);
}

TEST(VoiceCommandParser, DistinguishesTaskAndNavigationCancellation)
{
  const auto parse = [](const std::string & text) {
      return k1muse_manager::parse_voice_command(text, "小赛", "去", "取消导航", drugs);
    };
  EXPECT_EQ(parse(" 取消任务。 ").type, VoiceCommandType::CancelTask);
  EXPECT_EQ(parse("小赛取消导航").type, VoiceCommandType::Cancel);
  EXPECT_EQ(parse("不要取消任务").type, VoiceCommandType::None);
  EXPECT_EQ(parse("取消任务然后拿酒精").type, VoiceCommandType::None);
}

TEST(VoiceCommandParser, MatchesConfiguredCompleteCommands)
{
  const auto parse = [](const std::string & text) {
      return k1muse_manager::parse_voice_command(text, "阿赛", "前往", "停止导航");
    };
  const auto navigation = parse("  阿赛，前往取货区。 ");
  EXPECT_EQ(navigation.type, VoiceCommandType::Navigate);
  EXPECT_EQ(navigation.task_name, "取货区");
  EXPECT_EQ(parse("阿赛,停止导航!").type, VoiceCommandType::Cancel);
  EXPECT_EQ(parse("小赛去厨房").type, VoiceCommandType::None);
  EXPECT_EQ(parse("阿赛前往").type, VoiceCommandType::None);
  EXPECT_EQ(parse("今天天气怎么样").type, VoiceCommandType::None);
  EXPECT_EQ(parse("前往取货区").type, VoiceCommandType::None);
}

TEST(VoiceCommandParser, KeepsCompoundSuffixWhole)
{
  const auto command = k1muse_manager::parse_voice_command(
    "小赛去厨房拿盒子", "小赛", "去", "取消导航");
  EXPECT_EQ(command.type, VoiceCommandType::Navigate);
  EXPECT_EQ(command.task_name, "厨房拿盒子");
}

class FakeTaskServer : public rclcpp::Node
{
public:
  FakeTaskServer()
  : Node("fake_voice_task_server")
  {
    server_ = rclcpp_action::create_server<NavigateToTask>(
      this, "/k1muse/task/navigate",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToTask::Goal> goal) {
        names_.push_back(goal->task_name);
        return goal->task_name == "厨房" ?
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [this](const std::shared_ptr<ServerGoalHandle> goal) {
        cancel_received_ = goal == active_;
        return cancel_received_ ?
               rclcpp_action::CancelResponse::ACCEPT :
               rclcpp_action::CancelResponse::REJECT;
      },
      [this](const std::shared_ptr<ServerGoalHandle> goal) {active_ = goal;});
  }

  const std::vector<std::string> & names() const {return names_;}
  bool cancel_received() const {return cancel_received_;}
  bool has_active_goal() const {return active_ != nullptr;}

  void finish_canceled()
  {
    auto result = std::make_shared<NavigateToTask::Result>();
    result->message = "Canceled";
    active_->canceled(result);
    active_.reset();
  }

  void finish_succeeded()
  {
    auto result = std::make_shared<NavigateToTask::Result>();
    result->message = "Arrived";
    active_->succeed(result);
    active_.reset();
  }

private:
  std::vector<std::string> names_;
  bool cancel_received_{false};
  std::shared_ptr<ServerGoalHandle> active_;
  rclcpp_action::Server<NavigateToTask>::SharedPtr server_;
};

class VoiceCommandNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  bool spin_until(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(std::chrono::milliseconds(10));
      if (condition()) {
        return true;
      }
    }
    return false;
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
};

class FakeFetchServer : public rclcpp::Node
{
public:
  FakeFetchServer()
  : Node("fake_fetch_business")
  {
    server_ = rclcpp_action::create_server<FetchDrug>(
      this, "/k1muse/task/fetch_drug",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FetchDrug::Goal> goal) {
        requests.push_back(goal->items.front().drug_name);
        if (active || reserved_) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        bool known = false;
        for (const auto & drug : drugs) {
          known = known || drug.name == goal->items.front().drug_name;
        }
        if (!known) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        reserved_ = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<FetchHandle> goal) {
        return goal == active ? rclcpp_action::CancelResponse::ACCEPT :
               rclcpp_action::CancelResponse::REJECT;
      },
      [this](std::shared_ptr<FetchHandle> goal) {
        reserved_ = false;
        active = goal;
      });
    cancel_transport_ = create_client<action_msgs::srv::CancelGoal>(
      "/k1muse/task/fetch_drug/_action/cancel_goal");
    cancel_ = create_service<Trigger>("/k1muse/task/cancel",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++cancel_calls;
        response->success = active != nullptr;
        response->message = active ? "Simulated cancellation requested" : "No active task";
        if (active) {
          auto request = std::make_shared<action_msgs::srv::CancelGoal::Request>();
          request->goal_info.goal_id.uuid = active->get_goal_id();
          cancel_transport_->async_send_request(request);
        }
      });
  }

  void finish(rclcpp_action::ResultCode code)
  {
    auto result = std::make_shared<FetchDrug::Result>();
    result->message = "Simulated business result; no hardware execution";
    if (code == rclcpp_action::ResultCode::SUCCEEDED) {
      active->succeed(result);
    } else if (code == rclcpp_action::ResultCode::CANCELED) {
      active->canceled(result);
    } else {
      active->abort(result);
    }
    active.reset();
  }

  void feedback()
  {
    auto message = std::make_shared<FetchDrug::Feedback>();
    message->stage = "simulated_return";
    active->publish_feedback(message);
  }

  std::vector<std::string> requests;
  std::shared_ptr<FetchHandle> active;
  int cancel_calls{0};

private:
  bool reserved_{false};
  rclcpp_action::Server<FetchDrug>::SharedPtr server_;
  rclcpp::Service<Trigger>::SharedPtr cancel_;
  rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_transport_;
};

rclcpp::NodeOptions pharmacy_options()
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("address_word", "小赛"),
    rclcpp::Parameter("navigate_word", "去"),
    rclcpp::Parameter("cancel_navigation_word", "取消导航"),
    rclcpp::Parameter("drug_catalog_file",
      std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR) + "/drug_catalog.yaml")});
  return options;
}

TEST_F(VoiceCommandNodeTest, FetchResultsAndGlobalCancelAcrossClients)
{
  auto voice = k1muse_manager::make_voice_command_node(pharmacy_options(),{},{},{},
    {{"drugs",k1muse_manager::drug_catalog_json(drugs)},{"error",""}});
  auto server = std::make_shared<FakeFetchServer>();
  auto peer = std::make_shared<rclcpp::Node>("fetch_client_test_peer");
  auto transcript = std::make_shared<IntentPeer>(peer);
  auto direct = rclcpp_action::create_client<FetchDrug>(peer, "/k1muse/task/fetch_drug");
  auto cancel = peer->create_client<Trigger>("/k1muse/task/cancel");
  executor_.add_node(voice);
  executor_.add_node(server);
  executor_.add_node(peer);
  ASSERT_TRUE(spin_until([&]() {
      return transcript->ready() &&
             direct->action_server_is_ready() && cancel->service_is_ready();
    }));
  const auto publish = [&](const std::string & text) {
      std_msgs::msg::String message;
      message.data = text;
      transcript->submit(message);
    };
  publish("帮我拿阿莫西林。");
  ASSERT_TRUE(spin_until([&]() {return server->active != nullptr;}));
  ASSERT_EQ(server->requests, std::vector<std::string>{"阿莫西林"});
  server->feedback();
  publish("帮我拿酒精");
  spin_for(std::chrono::milliseconds(150));
  EXPECT_EQ(server->requests.size(), 1U);
  server->finish(rclcpp_action::ResultCode::SUCCEEDED);
  spin_for(std::chrono::milliseconds(150));

  publish("帮我拿感冒灵颗粒");
  ASSERT_TRUE(spin_until([&]() {return server->active != nullptr;}));
  server->finish(rclcpp_action::ResultCode::ABORTED);
  spin_for(std::chrono::milliseconds(150));

  // Direct client owns this goal; the idle voice client must still cancel it.
  FetchDrug::Goal goal;goal.items.emplace_back();goal.items[0].quantity=1;
  goal.items[0].drug_name = "酒精";
  auto direct_goal = direct->async_send_goal(goal);
  ASSERT_TRUE(spin_until([&]() {
      return direct_goal.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    }));
  ASSERT_NE(direct_goal.get(), nullptr);
  publish("取消任务");
  ASSERT_TRUE(spin_until([&]() {return server->active->is_canceling();}));
  EXPECT_GT(server->cancel_calls, 0);
  server->finish(rclcpp_action::ResultCode::CANCELED);
  spin_for(std::chrono::milliseconds(150));

  publish("取消任务");
  spin_for(std::chrono::milliseconds(150));
  publish("帮我拿布洛芬胶囊");
  ASSERT_TRUE(spin_until([&]() {return server->active != nullptr;}));
  EXPECT_FALSE(server->active->is_canceling());
  ASSERT_TRUE(spin_until([&] {return transcript->idle();}));
  publish("取消任务");
  ASSERT_TRUE(spin_until([&]() {return server->active->is_canceling();}));
  const auto count = server->requests.size();
  publish("帮我拿酒精");
  spin_for(std::chrono::milliseconds(150));
  EXPECT_EQ(server->requests.size(), count);  // Cancellation ACK does not release the slot.
  server->finish(rclcpp_action::ResultCode::CANCELED);
  spin_for(std::chrono::milliseconds(150));
  executor_.remove_node(peer);
  executor_.remove_node(server);
  executor_.remove_node(voice);
}

TEST_F(VoiceCommandNodeTest, BusyHandoffDropsNewVoiceUntilGoalResponse)
{
  auto voice = k1muse_manager::make_voice_command_node(pharmacy_options(),{},{},{},
    {{"drugs",k1muse_manager::drug_catalog_json(drugs)},{"error",""}});
  auto server = std::make_shared<FakeFetchServer>();
  auto peer = std::make_shared<rclcpp::Node>("pending_fetch_test_peer");
  auto transcript = std::make_shared<IntentPeer>(peer);
  auto direct = rclcpp_action::create_client<FetchDrug>(peer, "/k1muse/task/fetch_drug");
  auto cancel = peer->create_client<Trigger>("/k1muse/task/cancel");
  rclcpp::executors::SingleThreadedExecutor business_executor;
  business_executor.add_node(server);
  executor_.add_node(voice);
  executor_.add_node(peer);
  ASSERT_TRUE(spin_until([&]() {
      return transcript->ready() &&
             direct->action_server_is_ready() && cancel->service_is_ready();
    }));
  const auto publish = [&](const std::string & text) {
      std_msgs::msg::String message;
      message.data = text;
      transcript->submit(message);
    };
  nlohmann::json state;
  auto status = peer->create_subscription<std_msgs::msg::String>("/k1muse/voice/intent/status",
    rclcpp::QoS(1).reliable().transient_local(), [&](std_msgs::msg::String::ConstSharedPtr m) {
      state = nlohmann::json::parse(m->data);
    });
  publish("帮我拿阿莫西林");
  spin_for(std::chrono::milliseconds(5100));
  // Wait for the timer callback/event to be delivered under compiler/CI load.
  ASSERT_TRUE(spin_until([&]{return state.contains("goal_admission") && state["goal_admission"].value("status","")=="unresolved";}));
  EXPECT_EQ(state["goal_admission"]["status"], "unresolved");
  EXPECT_EQ(state["goal_admission"]["goal_id"].get<std::string>().size(), 32u);
  EXPECT_TRUE(state["business_busy"].get<bool>());
  EXPECT_TRUE(server->requests.empty());  // Backend is deliberately not spun yet.
  publish("取消任务");
  spin_for(std::chrono::milliseconds(150));
  ASSERT_TRUE(spin_until([&]() {
      business_executor.spin_some(std::chrono::milliseconds(10));
      return server->active && transcript->idle();
    }));
  ASSERT_EQ(server->requests.size(), 1U);
  EXPECT_FALSE(server->active->is_canceling());
  publish("取消任务");
  ASSERT_TRUE(spin_until([&] {
      business_executor.spin_some(std::chrono::milliseconds(10));
      return server->active->is_canceling();
    }));
  server->finish(rclcpp_action::ResultCode::CANCELED);
  spin_for(std::chrono::milliseconds(150));
  publish("帮我拿酒精");
  ASSERT_TRUE(spin_until([&]() {
      business_executor.spin_some(std::chrono::milliseconds(10));
      if (server->active) {
        return true;
      }
      // Keep processing the delayed result service before submitting a new utterance.
      publish("帮我拿酒精");
      return false;
    }));
  EXPECT_FALSE(server->active->is_canceling());
  server->finish(rclcpp_action::ResultCode::SUCCEEDED);
  business_executor.remove_node(server);
  executor_.remove_node(peer);
  executor_.remove_node(voice);
}

TEST_F(VoiceCommandNodeTest, SurveyAliasesShareOneActionAndOnlyCompleteTaskCancelsIt)
{
  using Survey=k1muse_interfaces::action::SurveyWarehouse;
  using Handle=rclcpp_action::ServerGoalHandle<Survey>;
  auto voice=k1muse_manager::make_voice_command_node(pharmacy_options(),{},{},{},
    {{"drugs",k1muse_manager::drug_catalog_json(drugs)},{"error",""}});
  auto peer=std::make_shared<rclcpp::Node>("survey_voice_peer");
  auto transcript=std::make_shared<IntentPeer>(peer);
  std::shared_ptr<Handle> active;unsigned requests=0;std::vector<std::string> goals;
  auto server=rclcpp_action::create_server<Survey>(peer,"/k1muse/task/survey",
    [&](const auto &,std::shared_ptr<const Survey::Goal> g){goals.push_back(g->drug_name);++requests;return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
    [](auto){return rclcpp_action::CancelResponse::ACCEPT;},[&](std::shared_ptr<Handle> h){active=h;});
  auto observer=rclcpp_action::create_client<Survey>(peer,"/k1muse/task/survey");
  executor_.add_node(voice);executor_.add_node(peer);
  ASSERT_TRUE(spin_until([&]{return transcript->ready() && observer->action_server_is_ready();}));
  std_msgs::msg::String message;message.data="统计药品数量";transcript->submit(message);
  ASSERT_TRUE(spin_until([&]{return bool(active) && transcript->idle();}));EXPECT_EQ(requests,1u);
  message.data="统计仓库药品数量";transcript->submit(message);spin_for(std::chrono::milliseconds(100));EXPECT_EQ(requests,1u);
  message.data="小赛取消导航";transcript->submit(message);spin_for(std::chrono::milliseconds(100));EXPECT_FALSE(active->is_canceling());
  message.data="取消任务";transcript->submit(message);
  ASSERT_TRUE(spin_until([&]{return active->is_canceling();}));
  auto result=std::make_shared<Survey::Result>();result->summary_json="{}";active->canceled(result);active.reset();
  spin_for(std::chrono::milliseconds(100));message.data="记录酒精的数量";transcript->submit(message);
  ASSERT_TRUE(spin_until([&]{return bool(active);}));EXPECT_EQ(requests,2u);EXPECT_EQ(goals,(std::vector<std::string>{"","酒精"}));active->succeed(result);
  spin_for(std::chrono::milliseconds(100));executor_.remove_node(voice);executor_.remove_node(peer);
}

TEST_F(VoiceCommandNodeTest, PharmacyCommandsDoNotReuseNavigationActions)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("address_word", "小赛"),
    rclcpp::Parameter("navigate_word", "去"),
    rclcpp::Parameter("cancel_navigation_word", "取消导航"),
    rclcpp::Parameter("drug_catalog_file",
      std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR) + "/drug_catalog.yaml")});
  auto voice = k1muse_manager::make_voice_command_node(options,{},{},{},
    {{"drugs",k1muse_manager::drug_catalog_json(drugs)},{"error",""}});
  auto server = std::make_shared<FakeTaskServer>();
  auto peer = std::make_shared<rclcpp::Node>("pharmacy_command_test_peer");
  auto transcript = std::make_shared<IntentPeer>(peer);
  auto probe = rclcpp_action::create_client<NavigateToTask>(peer, "/k1muse/task/navigate");
  executor_.add_node(voice);
  executor_.add_node(server);
  executor_.add_node(peer);
  ASSERT_TRUE(spin_until([&]() {
      return transcript->ready() && probe->action_server_is_ready();
    }));
  const auto publish = [&](const std::string & text) {
      std_msgs::msg::String message;
      message.data = text;
      transcript->submit(message);
    };
  for (const auto & text : {"帮我拿阿莫西林", "帮我拿感冒灵颗粒", "帮我拿布洛芬胶囊",
      "帮我拿酒精", "帮我拿部洛芬胶囊", "取消任务"})
  {
    publish(text);
    spin_for(std::chrono::milliseconds(150));
    EXPECT_TRUE(server->names().empty());
    EXPECT_FALSE(server->cancel_received());
  }
  publish("小赛去厨房");
  ASSERT_TRUE(spin_until([&]() {return server->has_active_goal();}));
  publish("帮我拿酒精");
  spin_for(std::chrono::milliseconds(150));
  publish("取消任务");
  spin_for(std::chrono::milliseconds(150));
  EXPECT_EQ(server->names().size(), 1U);
  EXPECT_FALSE(server->cancel_received());
  publish("小赛取消导航");
  ASSERT_TRUE(spin_until([&]() {return server->cancel_received();}));
  server->finish_canceled();
  executor_.remove_node(peer);
  executor_.remove_node(server);
  executor_.remove_node(voice);
}

TEST_F(VoiceCommandNodeTest, ForwardsOneGoalAndOnlyItsCancellation)
{
  EXPECT_THROW(k1muse_manager::make_voice_command_node(), std::invalid_argument);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("address_word", "小赛"),
    rclcpp::Parameter("navigate_word", "去"),
    rclcpp::Parameter("cancel_navigation_word", "取消导航")});
  auto voice = k1muse_manager::make_voice_command_node(options);
  auto server = std::make_shared<FakeTaskServer>();
  auto peer = std::make_shared<rclcpp::Node>("voice_command_test_peer");
  auto transcript = std::make_shared<IntentPeer>(peer);
  auto probe = rclcpp_action::create_client<NavigateToTask>(
    peer, "/k1muse/task/navigate");

  executor_.add_node(voice);
  executor_.add_node(server);
  executor_.add_node(peer);
  ASSERT_TRUE(spin_until([&]() {
      return transcript->ready() && probe->action_server_is_ready();
    }));

  const auto publish = [&transcript](const std::string & text) {
      std_msgs::msg::String message;
      message.data = text;
      transcript->submit(message);
    };
  const auto publish_until_count = [&](const std::string & text, std::size_t count) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (std::chrono::steady_clock::now() < deadline) {
        publish(text);
        for (int i = 0; i < 10; ++i) {
          executor_.spin_some(std::chrono::milliseconds(10));
          if (server->names().size() >= count) {
            return true;
          }
        }
      }
      return false;
    };

  publish("小赛取消导航");
  executor_.spin_some(std::chrono::milliseconds(50));
  EXPECT_FALSE(server->cancel_received());

  ASSERT_TRUE(publish_until_count("小赛去厨房拿盒子", 1));
  EXPECT_EQ(server->names()[0], "厨房拿盒子");

  ASSERT_TRUE(publish_until_count("小赛去厨房", 2));
  EXPECT_EQ(server->names()[1], "厨房");
  ASSERT_TRUE(spin_until([&] {return transcript->idle();}));
  publish("小赛去另一处");
  ASSERT_TRUE(spin_until([&] {return transcript->idle();}));
  publish("小赛取消导航");
  ASSERT_TRUE(spin_until([&]() {return server->cancel_received();}));
  EXPECT_EQ(server->names().size(), 2U);
  server->finish_canceled();

  ASSERT_TRUE(publish_until_count("小赛去厨房", 3));
  ASSERT_TRUE(spin_until([&]() {return server->has_active_goal();}));
  server->finish_succeeded();
  executor_.remove_node(peer);
  executor_.remove_node(server);
  executor_.remove_node(voice);
}

}  // namespace

TEST_F(VoiceCommandNodeTest, CompletionTimeoutRetainsOriginalWorkUntilLateAck)
{
  auto voice = k1muse_manager::make_voice_command_node(pharmacy_options(),{},{},{},
    {{"drugs",k1muse_manager::drug_catalog_json(drugs)},{"error",""}});
  auto peer = std::make_shared<rclcpp::Node>("completion_ack_peer");
  IntentPeer transcript(peer);transcript.hold_completion = true;
  nlohmann::json state;
  auto status = peer->create_subscription<std_msgs::msg::String>("/k1muse/voice/intent/status",
    rclcpp::QoS(1).reliable().transient_local(), [&](std_msgs::msg::String::ConstSharedPtr m) {
      state = nlohmann::json::parse(m->data);
    });
  executor_.add_node(voice);executor_.add_node(peer);
  ASSERT_TRUE(spin_until([&]{return transcript.ready();}));
  std_msgs::msg::String text;text.data="不是取药命令";transcript.submit(text);
  ASSERT_TRUE(spin_until([&]{return state.contains("completion") && state["completion"].value("status", "") == "unresolved";}));
  const auto id=state["completion"]["request_id"];
  transcript.acknowledge_completion();
  ASSERT_TRUE(spin_until([&]{return state["completion"].value("status", "") == "acknowledged";}));
  EXPECT_EQ(state["completion"]["request_id"],id);
  executor_.remove_node(peer);executor_.remove_node(voice);
}
