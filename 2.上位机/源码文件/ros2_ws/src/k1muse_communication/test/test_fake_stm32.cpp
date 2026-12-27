#include <gtest/gtest.h>

#include <geometry_msgs/msg/twist.hpp>
#include <k1muse_interfaces/action/arm_command.hpp>
#include <k1muse_interfaces/action/lift_command.hpp>
#include <k1muse_interfaces/msg/arm_status.hpp>
#include <k1muse_interfaces/msg/chassis_status.hpp>
#include <k1muse_interfaces/msg/lift_status.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <pty.h>
#include <sys/select.h>
#include <unistd.h>

#include "k1muse_communication/protocol.hpp"
#include "k1muse_communication/stm32_communication_node.hpp"

namespace protocol = k1muse_communication::protocol;

namespace
{

using namespace std::chrono_literals;

void append_float(std::vector<uint8_t> * bytes, float value)
{
  uint8_t raw[sizeof(float)];
  std::memcpy(raw, &value, sizeof(value));
  bytes->insert(bytes->end(), raw, raw + sizeof(raw));
}

void append_u32(std::vector<uint8_t> * bytes, uint32_t value)
{
  bytes->push_back(static_cast<uint8_t>(value));
  bytes->push_back(static_cast<uint8_t>(value >> 8U));
  bytes->push_back(static_cast<uint8_t>(value >> 16U));
  bytes->push_back(static_cast<uint8_t>(value >> 24U));
}

std::vector<uint8_t> make_status_frame()
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetChassis;
  frame.command = protocol::kChassisStatus;
  frame.sequence = 1;
  frame.payload = {0xD2, 0x04, 0x00, 0x00, 1, 0, 0, 0};
  append_float(&frame.payload, 1.0F);
  append_float(&frame.payload, 2.0F);
  append_float(&frame.payload, 0.5F);
  append_float(&frame.payload, 3.0F);
  append_float(&frame.payload, 4.0F);
  append_float(&frame.payload, 0.25F);
  return protocol::encode_frame(frame);
}

std::vector<uint8_t> make_lift_status_frame()
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetLift;
  frame.command = protocol::kLiftStatus;
  frame.sequence = 2;
  frame.payload = {1, 1, 0, 0};
  append_float(&frame.payload, 0.20F);
  append_float(&frame.payload, 0.25F);
  return protocol::encode_frame(frame);
}

std::vector<uint8_t> make_lift_result_frame(uint8_t result, uint8_t request_sequence)
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetLift;
  frame.command = protocol::kLiftResult;
  frame.sequence = 3;
  frame.payload = {
    request_sequence, protocol::kLiftMoveZ, protocol::kSourceHost, result, 0, 0};
  return protocol::encode_frame(frame);
}

std::vector<uint8_t> make_arm_status_frame()
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetArm;
  frame.command = protocol::kArmStatus;
  frame.sequence = 4;
  append_u32(&frame.payload, 123U);
  frame.payload.insert(frame.payload.end(), {4, 1, 1, 0, protocol::kArmMovePose, 2, 8, 0});
  for (float value : {0.1F, 0.2F, 0.3F, 0.4F, 0.5F, 0.6F, 0.7F, 0.8F}) {
    append_float(&frame.payload, value);
  }
  append_u32(&frame.payload, 0U);
  return protocol::encode_frame(frame);
}

std::vector<uint8_t> make_arm_result_frame(
  uint8_t result, uint8_t request_sequence, uint8_t request_command = protocol::kArmMovePose)
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetArm;
  frame.command = protocol::kArmResult;
  frame.sequence = 5;
  append_u32(&frame.payload, 456U);
  frame.payload.insert(
    frame.payload.end(),
    {request_sequence, request_command, protocol::kSourceHost, result, 7, 0, 3, 2});
  for (int index = 0; index < 12; ++index) {
    append_float(&frame.payload, 0.0F);
  }
  return protocol::encode_frame(frame);
}

class FakeStm32
{
public:
  FakeStm32()
  {
    char directory_template[] = "/tmp/k1muse_fake_stm32_XXXXXX";
    directory_ = ::mkdtemp(directory_template);
    EXPECT_FALSE(directory_.empty());
    device_ = directory_ + "/stm32";
    replace_pty();
  }

  ~FakeStm32()
  {
    if (master_fd_ >= 0) {
      ::close(master_fd_);
    }
    if (!device_.empty()) {
      ::unlink(device_.c_str());
    }
    if (!directory_.empty()) {
      ::rmdir(directory_.c_str());
    }
  }

  const std::string & device() const
  {
    return device_;
  }

  void reconnect()
  {
    replace_pty();
    std::lock_guard<std::mutex> lock(frames_mutex_);
    received_frames_.clear();
  }

  void send_malformed_and_status()
  {
    const std::array<uint8_t, 8> malformed{
      protocol::kSof1, protocol::kSof2, protocol::kSourceMcu, protocol::kTargetChassis,
      protocol::kChassisStatus, 1, 0, 0};
    const auto status = make_status_frame();
    ::write(master_fd_, malformed.data(), malformed.size());
    ::write(master_fd_, status.data(), 5);
    ::write(master_fd_, status.data() + 5, status.size() - 5);
  }

  bool received_command(uint8_t command)
  {
    read_host_data();
    std::lock_guard<std::mutex> lock(frames_mutex_);
    for (const auto & frame : received_frames_) {
      if (frame.command == command) {
        return true;
      }
    }
    return false;
  }

  bool take_command(uint8_t target, uint8_t command, protocol::Frame * frame)
  {
    read_host_data();
    std::lock_guard<std::mutex> lock(frames_mutex_);
    for (auto it = received_frames_.begin(); it != received_frames_.end(); ++it) {
      if (it->target == target && it->command == command) {
        *frame = *it;
        received_frames_.erase(it);
        return true;
      }
    }
    return false;
  }

  void send(const std::vector<uint8_t> & bytes)
  {
    ASSERT_EQ(::write(master_fd_, bytes.data(), bytes.size()), static_cast<ssize_t>(bytes.size()));
  }

  void fill_host_output()
  {
    const int fd = ::open(device_.c_str(), O_WRONLY | O_NONBLOCK);
    ASSERT_GE(fd, 0);
    std::array<uint8_t, 4096> bytes{};
    while (::write(fd, bytes.data(), bytes.size()) > 0) {}
    EXPECT_EQ(errno, EAGAIN);
    ::close(fd);
  }

private:
  void replace_pty()
  {
    int master_fd = -1;
    int slave_fd = -1;
    char slave_name[128]{};
    ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
    ASSERT_EQ(::close(slave_fd), 0);

    const std::string temporary_link = device_ + ".new";
    ASSERT_EQ(::symlink(slave_name, temporary_link.c_str()), 0);
    ASSERT_EQ(::rename(temporary_link.c_str(), device_.c_str()), 0);
    const int old_master_fd = master_fd_;
    master_fd_ = master_fd;
    if (old_master_fd >= 0) {
      ::close(old_master_fd);
    }
  }

  void read_host_data()
  {
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(master_fd_, &read_fds);
    timeval timeout{0, 0};
    if (::select(master_fd_ + 1, &read_fds, nullptr, nullptr, &timeout) <= 0) {
      return;
    }

    std::array<uint8_t, 256> bytes{};
    const ssize_t count = ::read(master_fd_, bytes.data(), bytes.size());
    if (count <= 0) {
      return;
    }
    const auto result = parser_.consume(bytes.data(), static_cast<size_t>(count));
    std::lock_guard<std::mutex> lock(frames_mutex_);
    received_frames_.insert(
      received_frames_.end(), result.frames.begin(), result.frames.end());
  }

  int master_fd_{-1};
  std::string directory_;
  std::string device_;
  protocol::StreamParser parser_;
  std::mutex frames_mutex_;
  std::vector<protocol::Frame> received_frames_;
};

class FakeStm32Test : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    fake_ = std::make_unique<FakeStm32>();

    rclcpp::NodeOptions communication_options;
    communication_options.use_intra_process_comms(true);
    communication_options.parameter_overrides(
      {
        rclcpp::Parameter("serial_device", fake_->device()),
        rclcpp::Parameter("cmd_vel_timeout_ms", 100),
        rclcpp::Parameter("reconnect_period_ms", 50),
      });
    communication_node_ = k1muse_communication::make_stm32_communication_node(
      communication_options);

    rclcpp::NodeOptions test_options;
    test_options.use_intra_process_comms(true);
    test_node_ = std::make_shared<rclcpp::Node>("fake_stm32_test", test_options);
    status_subscription_ = test_node_->create_subscription<
      k1muse_interfaces::msg::ChassisStatus>(
      "/k1muse/chassis/status", 10,
      [this](const k1muse_interfaces::msg::ChassisStatus::SharedPtr message) {
        statuses_.push_back(*message);
      });
    lift_status_subscription_ = test_node_->create_subscription<
      k1muse_interfaces::msg::LiftStatus>(
      "/k1muse/lift/status", 10,
      [this](const k1muse_interfaces::msg::LiftStatus::SharedPtr message) {
        lift_statuses_.push_back(*message);
      });
    arm_status_subscription_ = test_node_->create_subscription<
      k1muse_interfaces::msg::ArmStatus>(
      "/k1muse/arm/status", 10,
      [this](const k1muse_interfaces::msg::ArmStatus::SharedPtr message) {
        arm_statuses_.push_back(*message);
      });
    command_publisher_ = test_node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    lift_action_client_ = rclcpp_action::create_client<k1muse_interfaces::action::LiftCommand>(
      test_node_, "/k1muse/lift/command");
    arm_action_client_ = rclcpp_action::create_client<k1muse_interfaces::action::ArmCommand>(
      test_node_, "/k1muse/arm/command");

    executor_->add_node(communication_node_);
    executor_->add_node(test_node_);
  }

  void TearDown() override
  {
    executor_->remove_node(test_node_);
    executor_->remove_node(communication_node_);
    command_publisher_.reset();
    status_subscription_.reset();
    lift_status_subscription_.reset();
    arm_status_subscription_.reset();
    lift_action_client_.reset();
    arm_action_client_.reset();
    test_node_.reset();
    communication_node_.reset();
    fake_.reset();
    executor_.reset();
    rclcpp::shutdown();
  }

  template<typename Predicate>
  bool wait_until(Predicate predicate, std::chrono::milliseconds timeout = 2s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  FakeStm32 * fake()
  {
    return fake_.get();
  }

  void publish_motion()
  {
    geometry_msgs::msg::Twist command;
    command.linear.x = 0.25;
    command_publisher_->publish(command);
  }

  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::unique_ptr<FakeStm32> fake_;
  rclcpp::Node::SharedPtr communication_node_;
  rclcpp::Node::SharedPtr test_node_;
  rclcpp::Subscription<k1muse_interfaces::msg::ChassisStatus>::SharedPtr status_subscription_;
  rclcpp::Subscription<k1muse_interfaces::msg::LiftStatus>::SharedPtr lift_status_subscription_;
  rclcpp::Subscription<k1muse_interfaces::msg::ArmStatus>::SharedPtr arm_status_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp_action::Client<k1muse_interfaces::action::LiftCommand>::SharedPtr lift_action_client_;
  rclcpp_action::Client<k1muse_interfaces::action::ArmCommand>::SharedPtr arm_action_client_;
  std::vector<k1muse_interfaces::msg::ChassisStatus> statuses_;
  std::vector<k1muse_interfaces::msg::LiftStatus> lift_statuses_;
  std::vector<k1muse_interfaces::msg::ArmStatus> arm_statuses_;
};

TEST_F(FakeStm32Test, PublishesStatusSendsMovStopsAndDoesNotReplayAfterReconnect)
{
  ASSERT_TRUE(
    wait_until(
      [this]() {
        fake()->send_malformed_and_status();
        return !statuses_.empty();
      }));
  EXPECT_EQ(statuses_.back().tick_ms, 1234U);
  EXPECT_FLOAT_EQ(statuses_.back().wcs_direction, 0.25F);

  ASSERT_TRUE(
    wait_until(
      [this]() {
        publish_motion();
        return fake()->received_command(protocol::kChassisMov);
      }));

  const size_t status_count = statuses_.size();
  fake()->reconnect();
  ASSERT_TRUE(
    wait_until(
      [this, status_count]() {
        fake()->send_malformed_and_status();
        return statuses_.size() > status_count;
      }));
  EXPECT_FALSE(fake()->received_command(protocol::kChassisMov));

  ASSERT_TRUE(
    wait_until(
      [this]() {
        publish_motion();
        return fake()->received_command(protocol::kChassisMov);
      }));
  ASSERT_TRUE(
    wait_until(
      [this]() {
        return fake()->received_command(protocol::kChassisStop);
      }, 1s));
}

TEST_F(FakeStm32Test, BackpressureDoesNotHoldExecutorFor100Milliseconds)
{
  ASSERT_TRUE(
    wait_until(
      [this]() {
        fake()->send_malformed_and_status();
        return !statuses_.empty();
      }));
  fake()->fill_host_output();
  unsigned ticks = 0;
  auto timer = test_node_->create_wall_timer(1ms, [&ticks]() {++ticks;});
  publish_motion();
  auto longest = std::chrono::steady_clock::duration::zero();
  for (int i = 0; i < 10; ++i) {
    std::this_thread::sleep_for(2ms);
    const auto started = std::chrono::steady_clock::now();
    executor_->spin_some();
    longest = std::max(longest, std::chrono::steady_clock::now() - started);
  }
  RecordProperty(
    "max_spin_us", static_cast<int>(std::chrono::duration_cast<std::chrono::microseconds>(
      longest).count()));
  EXPECT_LT(longest, 75ms);
  EXPECT_GT(ticks, 0U);
}

TEST_F(FakeStm32Test, BurstUsesOnlyLatestMotion)
{
  ASSERT_TRUE(
    wait_until(
      [this]() {
        fake()->send_malformed_and_status();
        return !statuses_.empty();
      }));
  for (const double speed : {0.1, 0.2, 0.3}) {
    geometry_msgs::msg::Twist command;
    command.linear.x = speed;
    command_publisher_->publish(command);
  }
  executor_->spin_some();
  protocol::Frame frame;
  ASSERT_TRUE(fake()->take_command(protocol::kTargetChassis, protocol::kChassisMov, &frame));
  const auto expected = protocol::make_chassis_mov(frame.sequence, 0.3, 0, 0);
  EXPECT_EQ(frame.payload, expected.payload);
  EXPECT_FALSE(fake()->received_command(protocol::kChassisMov));
}

TEST_F(FakeStm32Test, InvalidMotionSendsStopWithoutMov)
{
  ASSERT_TRUE(
    wait_until(
      [this]() {
        fake()->send_malformed_and_status();
        return !statuses_.empty();
      }));

  std::array<geometry_msgs::msg::Twist, 3> invalid{
    geometry_msgs::msg::Twist(), geometry_msgs::msg::Twist(), geometry_msgs::msg::Twist()};
  invalid[0].linear.x = std::numeric_limits<double>::quiet_NaN();
  invalid[1].linear.x = std::numeric_limits<double>::infinity();
  invalid[2].angular.z = std::numeric_limits<double>::max();
  for (const auto & command : invalid) {
    command_publisher_->publish(command);
    protocol::Frame stop;
    ASSERT_TRUE(
      wait_until(
        [this, &stop]() {
          return fake()->take_command(protocol::kTargetChassis, protocol::kChassisStop, &stop);
        }));
    EXPECT_FALSE(fake()->received_command(protocol::kChassisMov));
  }
}

TEST_F(FakeStm32Test, OperatorStopWaitsForMatchingTerminalAndRetiresLostOriginalResult)
{
  using Arm=k1muse_interfaces::action::ArmCommand;
  auto stop=test_node_->create_client<std_srvs::srv::Trigger>("/k1muse/arm/stop");
  ASSERT_TRUE(wait_until([&] {return stop->service_is_ready() && arm_action_client_->wait_for_action_server(0s);}));
  Arm::Goal goal;goal.command=Arm::Goal::MOVE_POSE;goal.x=.2;goal.z=.1;
  auto accepted=arm_action_client_->async_send_goal(goal);
  ASSERT_TRUE(wait_until([&] {return accepted.wait_for(0ms)==std::future_status::ready;}));
  const auto handle=accepted.get();ASSERT_TRUE(handle);
  auto original=arm_action_client_->async_get_result(handle);
  auto stopped=stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  protocol::Frame command;
  ASSERT_TRUE(wait_until([&] {return fake()->take_command(protocol::kTargetArm,protocol::kArmStop,&command);}));
  EXPECT_EQ(stopped.wait_for(0ms),std::future_status::timeout);
  auto collision=arm_action_client_->async_send_goal(goal);
  ASSERT_TRUE(wait_until([&] {return collision.wait_for(0ms)==std::future_status::ready;}));
  EXPECT_FALSE(collision.get());
  const auto terminal=[&](uint8_t seq) {
    protocol::Frame reply;reply.source=protocol::kSourceMcu;reply.target=protocol::kTargetArm;
    reply.command=protocol::kArmResult;reply.sequence=40;
    append_u32(&reply.payload,1000);
    reply.payload.insert(reply.payload.end(),{seq,protocol::kArmStop,protocol::kSourceHost,protocol::kResultCompleted,0,0,0,0});
    for(int i=0;i<12;++i) {append_float(&reply.payload,0);}
    fake()->send(protocol::encode_frame(reply));
  };
  terminal(command.sequence+1U);
  wait_until([&] {return stopped.wait_for(0ms)==std::future_status::ready;},50ms);
  EXPECT_EQ(stopped.wait_for(0ms),std::future_status::timeout);
  terminal(command.sequence);
  ASSERT_TRUE(wait_until([&] {return stopped.wait_for(0ms)==std::future_status::ready && original.wait_for(0ms)==std::future_status::ready;}));
  EXPECT_TRUE(stopped.get()->success);
  EXPECT_EQ(original.get().code,rclcpp_action::ResultCode::ABORTED);
  auto next=arm_action_client_->async_send_goal(goal);
  ASSERT_TRUE(wait_until([&] {return next.wait_for(0ms)==std::future_status::ready;}));
  EXPECT_TRUE(next.get());
}

TEST_F(FakeStm32Test, CorrelatesLiftAndArmResultsToActions)
{
  ASSERT_TRUE(wait_until([this]() {return lift_action_client_->wait_for_action_server(0s);}));
  ASSERT_TRUE(wait_until([this]() {return arm_action_client_->wait_for_action_server(0s);}));

  k1muse_interfaces::action::LiftCommand::Goal lift_goal;
  lift_goal.command = k1muse_interfaces::action::LiftCommand::Goal::MOVE_Z;
  lift_goal.target_z_m = 0.25F;
  auto lift_goal_future = lift_action_client_->async_send_goal(lift_goal);
  ASSERT_TRUE(
    wait_until(
      [&lift_goal_future]() {
        return lift_goal_future.wait_for(0ms) == std::future_status::ready;
      }));
  const auto lift_goal_handle = lift_goal_future.get();
  ASSERT_NE(lift_goal_handle, nullptr);
  auto lift_result_future = lift_action_client_->async_get_result(lift_goal_handle);

  protocol::Frame lift_command;
  ASSERT_TRUE(
    wait_until(
      [this, &lift_command]() {
        return fake()->take_command(protocol::kTargetLift, protocol::kLiftMoveZ, &lift_command);
      }));
  fake()->send(make_lift_status_frame());
  fake()->send(make_lift_result_frame(protocol::kResultAccepted, lift_command.sequence));
  ASSERT_TRUE(wait_until([this]() {return !lift_statuses_.empty();}));
  EXPECT_EQ(lift_statuses_.back().is_homed, 1U);
  EXPECT_EQ(lift_result_future.wait_for(0ms), std::future_status::timeout);
  fake()->send(make_lift_result_frame(protocol::kResultCompleted, lift_command.sequence));
  ASSERT_TRUE(
    wait_until(
      [&lift_result_future]() {
        return lift_result_future.wait_for(0ms) == std::future_status::ready;
      }));
  const auto lift_result = lift_result_future.get();
  EXPECT_EQ(lift_result.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(lift_result.result, nullptr);
  EXPECT_EQ(lift_result.result->result, protocol::kResultCompleted);

  k1muse_interfaces::action::ArmCommand::Goal arm_goal;
  arm_goal.command = k1muse_interfaces::action::ArmCommand::Goal::MOVE_POSE;
  arm_goal.x = 0.2F;
  arm_goal.y = 0.0F;
  arm_goal.z = 0.1F;
  arm_goal.roll = 0.0F;
  arm_goal.pitch = 1.0F;
  arm_goal.target_rad = 0.0F;
  auto arm_goal_future = arm_action_client_->async_send_goal(arm_goal);
  ASSERT_TRUE(
    wait_until(
      [&arm_goal_future]() {
        return arm_goal_future.wait_for(0ms) == std::future_status::ready;
      }));
  const auto arm_goal_handle = arm_goal_future.get();
  ASSERT_NE(arm_goal_handle, nullptr);
  auto arm_result_future = arm_action_client_->async_get_result(arm_goal_handle);

  protocol::Frame arm_command;
  ASSERT_TRUE(
    wait_until(
      [this, &arm_command]() {
        return fake()->take_command(protocol::kTargetArm, protocol::kArmMovePose, &arm_command);
      }));
  fake()->send(make_arm_status_frame());
  fake()->send(make_arm_result_frame(protocol::kResultRejected, arm_command.sequence + 1U));
  ASSERT_TRUE(wait_until([this]() {return !arm_statuses_.empty();}));
  EXPECT_EQ(arm_statuses_.back().active_seq, 8U);
  EXPECT_EQ(arm_result_future.wait_for(0ms), std::future_status::timeout);
  fake()->send(make_arm_result_frame(protocol::kResultRejected, arm_command.sequence));
  ASSERT_TRUE(
    wait_until(
      [&arm_result_future]() {
        return arm_result_future.wait_for(0ms) == std::future_status::ready;
      }));
  const auto arm_result = arm_result_future.get();
  EXPECT_EQ(arm_result.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(arm_result.result, nullptr);
  EXPECT_EQ(arm_result.result->result, protocol::kResultRejected);
  EXPECT_EQ(arm_result.result->reason, 7U);
}

TEST_F(FakeStm32Test, ArmExecutionIsCorrelatedButOnlyRealResultCompletesAction)
{
  using Arm=k1muse_interfaces::action::ArmCommand;
  ASSERT_TRUE(wait_until([this] {return arm_action_client_->wait_for_action_server(0s);}));
  for(const auto cmd:{Arm::Goal::TOP_PICK_PLACE_LEFT,Arm::Goal::PLACE_LEFT,Arm::Goal::PLACE_RIGHT,
    Arm::Goal::FRONT_PICK_HOLD,Arm::Goal::FRONT_PICK_PLACE_LEFT,Arm::Goal::FRONT_PICK_PLACE_RIGHT}) {
    for(bool include_execution:{true,false}) {
    Arm::Goal goal;goal.command=cmd;
    goal.x=.31f;goal.z=-.04f;goal.expected_lift_z_m=.15f;
    auto sent=arm_action_client_->async_send_goal(goal);
    ASSERT_TRUE(wait_until([&] {return sent.wait_for(0ms)==std::future_status::ready;}));
    ASSERT_TRUE(sent.get());auto result=arm_action_client_->async_get_result(sent.get());
    protocol::Frame command;
    ASSERT_TRUE(wait_until([&] {return fake()->take_command(protocol::kTargetArm,goal.command,&command);}));
    const bool tray_only=cmd==Arm::Goal::PLACE_LEFT || cmd==Arm::Goal::PLACE_RIGHT;
    EXPECT_EQ(command.payload.size(),tray_only?4u:16u);
    EXPECT_EQ(command.command,cmd);
    std::vector<uint8_t> payload;
    if(!tray_only) {for(float v:{goal.x,goal.y,goal.z}) {append_float(&payload,v);}}
    append_float(&payload,goal.expected_lift_z_m);
    EXPECT_EQ(command.payload,payload);
    protocol::Frame execution;execution.source=protocol::kSourceMcu;execution.target=protocol::kTargetArm;execution.command=protocol::kArmExecution;
    append_u32(&execution.payload,123);
    const bool hand=cmd==Arm::Goal::FRONT_PICK_HOLD;
    const uint8_t count=tray_only?10:cmd==Arm::Goal::TOP_PICK_PLACE_LEFT?16:hand?7:17;
    const uint8_t cargo=hand?2:3;
    execution.payload.insert(execution.payload.end(),{command.sequence,goal.command,protocol::kSourceHost,2,count,count,cargo,0});
    append_float(&execution.payload,1.f);
    if(include_execution) {fake()->send(protocol::encode_frame(execution));}
    else {++execution.payload[4];fake()->send(protocol::encode_frame(execution));}
    fake()->send(make_arm_status_frame());
    ASSERT_TRUE(wait_until([this] {return !arm_statuses_.empty();}));
    EXPECT_EQ(result.wait_for(0ms),std::future_status::timeout);
    fake()->send(make_arm_result_frame(protocol::kResultCompleted,command.sequence,goal.command));
    ASSERT_TRUE(wait_until([&] {return result.wait_for(0ms)==std::future_status::ready;}));
    const auto reply=result.get();EXPECT_EQ(reply.code,rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_TRUE(reply.result);EXPECT_EQ(reply.result->exec_valid,include_execution);
    if(include_execution) {EXPECT_EQ(reply.result->holding,cargo);EXPECT_EQ(reply.result->exec_step,count);}
  }
  }
}

TEST_F(FakeStm32Test, DisconnectEndsPendingArmAction)
{
  ASSERT_TRUE(wait_until([this]() {return arm_action_client_->wait_for_action_server(0s);}));
  ASSERT_TRUE(
    wait_until(
      [this]() {
        fake()->send_malformed_and_status();
        return !statuses_.empty();
      }));

  k1muse_interfaces::action::ArmCommand::Goal goal;
  goal.command = k1muse_interfaces::action::ArmCommand::Goal::HOME;
  auto goal_future = arm_action_client_->async_send_goal(goal);
  ASSERT_TRUE(
    wait_until(
      [&goal_future]() {
        return goal_future.wait_for(0ms) == std::future_status::ready;
      }));
  const auto goal_handle = goal_future.get();
  ASSERT_NE(goal_handle, nullptr);
  auto result_future = arm_action_client_->async_get_result(goal_handle);
  protocol::Frame command;
  ASSERT_TRUE(
    wait_until(
      [this, &command]() {
        return fake()->take_command(protocol::kTargetArm, protocol::kArmHome, &command);
      }));

  const size_t status_count = statuses_.size();
  fake()->reconnect();
  ASSERT_TRUE(
    wait_until(
      [&result_future]() {
        return result_future.wait_for(0ms) == std::future_status::ready;
      }));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(
    wait_until(
      [this, status_count]() {
        fake()->send_malformed_and_status();
        return statuses_.size() > status_count;
      }));

  auto next_goal_future = arm_action_client_->async_send_goal(goal);
  ASSERT_TRUE(
    wait_until(
      [&next_goal_future]() {
        return next_goal_future.wait_for(0ms) == std::future_status::ready;
      }));
  const auto next_goal_handle = next_goal_future.get();
  ASSERT_NE(next_goal_handle, nullptr);
  auto next_result_future = arm_action_client_->async_get_result(next_goal_handle);
  ASSERT_TRUE(
    wait_until(
      [this, &command]() {
        return fake()->take_command(protocol::kTargetArm, protocol::kArmHome, &command);
      }));
  fake()->send(
    make_arm_result_frame(
      protocol::kResultCompleted, command.sequence, protocol::kArmHome));
  ASSERT_TRUE(
    wait_until(
      [&next_result_future]() {
        return next_result_future.wait_for(0ms) == std::future_status::ready;
      }));
  EXPECT_EQ(next_result_future.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

}  // namespace

TEST_F(FakeStm32Test, ReconnectDropsOldSoftwarePartialFrame)
{
  ASSERT_TRUE(wait_until([&]{fake_->send(make_status_frame());return !statuses_.empty();}));
  // A valid-looking header that claims a 64-byte payload blocks a new 40-byte
  // status behind it unless the software parser is reset on reconnect.
  std::vector<uint8_t> partial{protocol::kSof1, protocol::kSof2, protocol::kSourceMcu,
    protocol::kTargetChassis, protocol::kChassisStatus, 99, 64, 0};
  fake_->send(partial);
  for (int i=0;i<15;++i) {executor_->spin_some();std::this_thread::sleep_for(10ms);}
  fake_->reconnect();
  for (int i=0;i<30;++i) {executor_->spin_some();std::this_thread::sleep_for(10ms);}
  statuses_.clear();fake_->send(make_status_frame());
  EXPECT_TRUE(wait_until([&]{return !statuses_.empty();}));
}
