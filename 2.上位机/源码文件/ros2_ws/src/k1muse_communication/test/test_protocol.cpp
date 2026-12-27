#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "k1muse_communication/protocol.hpp"

namespace protocol = k1muse_communication::protocol;

namespace
{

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

protocol::Frame make_status_frame()
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetChassis;
  frame.command = protocol::kChassisStatus;
  frame.sequence = 9;
  frame.payload = {0x78, 0x56, 0x34, 0x12, 1, 0, 0x05, 0};
  append_float(&frame.payload, 1.0F);
  append_float(&frame.payload, -2.0F);
  append_float(&frame.payload, 0.5F);
  append_float(&frame.payload, 3.0F);
  append_float(&frame.payload, 4.0F);
  append_float(&frame.payload, -1.5F);
  return frame;
}

protocol::Frame make_lift_status_frame()
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetLift;
  frame.command = protocol::kLiftStatus;
  frame.sequence = 3;
  frame.payload = {1, 0, 0, 0};
  append_float(&frame.payload, 0.24F);
  append_float(&frame.payload, 0.31F);
  return frame;
}

protocol::Frame make_lift_result_frame(uint8_t result, uint8_t request_sequence)
{
  return protocol::Frame{
    protocol::kSourceMcu, protocol::kTargetLift, protocol::kLiftResult, 4,
    {request_sequence, protocol::kLiftMoveZ, protocol::kSourceHost, result, 2, 3}};
}

protocol::Frame make_arm_status_frame()
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetArm;
  frame.command = protocol::kArmStatus;
  frame.sequence = 5;
  append_u32(&frame.payload, 321U);
  frame.payload.insert(frame.payload.end(), {3, 0, 1, 0, protocol::kArmMovePose, 2, 9, 0});
  for (float value : {0.1F, 0.2F, 0.3F, 0.4F, 0.5F, 0.6F, 0.7F, 0.8F}) {
    append_float(&frame.payload, value);
  }
  append_u32(&frame.payload, 0x40U);
  return frame;
}

protocol::Frame make_arm_result_frame(uint8_t result, uint8_t request_sequence)
{
  protocol::Frame frame;
  frame.source = protocol::kSourceMcu;
  frame.target = protocol::kTargetArm;
  frame.command = protocol::kArmResult;
  frame.sequence = 6;
  append_u32(&frame.payload, 654U);
  frame.payload.insert(
    frame.payload.end(),
    {request_sequence, protocol::kArmMovePose, protocol::kSourceHost, result, 7, 4, 3, 2});
  for (int index = 0; index < 12; ++index) {
    append_float(&frame.payload, static_cast<float>(index));
  }
  return frame;
}

}  // namespace

TEST(Protocol, Crc8AtmKnownVector)
{
  constexpr char data[] = "123456789";
  EXPECT_EQ(protocol::crc8_atm(reinterpret_cast<const uint8_t *>(data), 9), 0xF4U);
}

TEST(Protocol, EncodesChassisMov)
{
  const auto frame = protocol::make_chassis_mov(7, 3.0, 4.0, -0.5);
  EXPECT_EQ(frame.source, protocol::kSourceHost);
  EXPECT_EQ(frame.target, protocol::kTargetChassis);
  EXPECT_EQ(frame.command, protocol::kChassisMov);
  EXPECT_EQ(frame.payload.size(), 13U);

  const auto bytes = protocol::encode_frame(frame);
  ASSERT_EQ(bytes.size(), 21U);
  EXPECT_EQ(bytes[0], protocol::kSof1);
  EXPECT_EQ(bytes[1], protocol::kSof2);
  EXPECT_EQ(bytes[6], 13U);
  EXPECT_EQ(bytes.back(), protocol::crc8_atm(bytes.data() + 2, bytes.size() - 3));
}

TEST(Protocol, ParsesFragmentedAndCoalescedFrames)
{
  const auto first = protocol::encode_frame(make_status_frame());
  auto second_frame = make_status_frame();
  second_frame.sequence = 10;
  const auto second = protocol::encode_frame(second_frame);

  protocol::StreamParser parser;
  const auto partial = parser.consume(first.data(), 5);
  EXPECT_TRUE(partial.frames.empty());
  const auto completed = parser.consume(first.data() + 5, first.size() - 5);
  ASSERT_EQ(completed.frames.size(), 1U);

  std::vector<uint8_t> combined = first;
  combined.insert(combined.end(), second.begin(), second.end());
  const auto coalesced = parser.consume(combined.data(), combined.size());
  ASSERT_EQ(coalesced.frames.size(), 2U);
  EXPECT_EQ(coalesced.frames[1].sequence, 10U);
}

TEST(Protocol, RejectsBadFrameAndRecovers)
{
  auto invalid = protocol::encode_frame(make_status_frame());
  invalid.back() ^= 0xFFU;
  const auto valid = protocol::encode_frame(make_status_frame());
  invalid.insert(invalid.end(), valid.begin(), valid.end());

  protocol::StreamParser parser;
  const auto result = parser.consume(invalid.data(), invalid.size());
  EXPECT_EQ(result.rejected_frames, 1U);
  ASSERT_EQ(result.frames.size(), 1U);
  EXPECT_EQ(result.frames.front().command, protocol::kChassisStatus);
}

TEST(Protocol, DecodesChassisStatus)
{
  protocol::ChassisStatus status;
  ASSERT_TRUE(protocol::decode_chassis_status(make_status_frame(), &status));
  EXPECT_EQ(status.tick_ms, 0x12345678U);
  EXPECT_EQ(status.state, 1U);
  EXPECT_EQ(status.motor_block_flags, 0x05U);
  EXPECT_FLOAT_EQ(status.wcs_vx, 1.0F);
  EXPECT_FLOAT_EQ(status.wcs_vy, -2.0F);
  EXPECT_FLOAT_EQ(status.wcs_direction, -1.5F);
}

TEST(Protocol, EncodesLiftAndArmCommands)
{
  const auto lift = protocol::make_lift_move_z(7, 0.25F);
  EXPECT_EQ(lift.target, protocol::kTargetLift);
  EXPECT_EQ(lift.command, protocol::kLiftMoveZ);
  EXPECT_EQ(lift.payload.size(), 4U);

  const auto pose = protocol::make_arm_move_pose(8, 0.1F, 0.2F, 0.3F, 0.4F, 0.5F);
  EXPECT_EQ(pose.target, protocol::kTargetArm);
  EXPECT_EQ(pose.command, protocol::kArmMovePose);
  EXPECT_EQ(pose.payload.size(), 20U);
  EXPECT_EQ(protocol::make_arm_gripper(9, 1.3F).command, protocol::kArmGripper);
  EXPECT_EQ(protocol::make_arm_grip(10).command, protocol::kArmGrip);
}

TEST(Protocol, DecodesLiftStatusAndResult)
{
  protocol::LiftStatus status;
  ASSERT_TRUE(protocol::decode_lift_status(make_lift_status_frame(), &status));
  EXPECT_EQ(status.is_homed, 1U);
  EXPECT_FLOAT_EQ(status.current_z, 0.24F);
  EXPECT_FLOAT_EQ(status.target_z, 0.31F);

  protocol::LiftResult result;
  ASSERT_TRUE(
    protocol::decode_lift_result(
      make_lift_result_frame(protocol::kResultCompleted, 42), &result));
  EXPECT_EQ(result.request_seq, 42U);
  EXPECT_EQ(result.request_cmd, protocol::kLiftMoveZ);
  EXPECT_EQ(result.request_source, protocol::kSourceHost);
  EXPECT_EQ(result.result, protocol::kResultCompleted);
  EXPECT_EQ(result.reject_reason, 2U);
  EXPECT_EQ(result.fault_reason, 3U);
}

TEST(Protocol, DecodesArmStatusAndResult)
{
  protocol::ArmStatus status;
  ASSERT_TRUE(protocol::decode_arm_status(make_arm_status_frame(), &status));
  EXPECT_EQ(status.tick_ms, 321U);
  EXPECT_EQ(status.active_cmd, protocol::kArmMovePose);
  EXPECT_EQ(status.active_source, protocol::kSourceHost);
  EXPECT_EQ(status.active_seq, 9U);
  EXPECT_FLOAT_EQ(status.current_z, 0.3F);
  EXPECT_FLOAT_EQ(status.target_gripper_rad, 0.8F);
  EXPECT_EQ(status.fault_flags, 0x40U);

  protocol::ArmResult result;
  ASSERT_TRUE(
    protocol::decode_arm_result(
      make_arm_result_frame(protocol::kResultRejected, 43), &result));
  EXPECT_EQ(result.tick_ms, 654U);
  EXPECT_EQ(result.request_seq, 43U);
  EXPECT_EQ(result.request_cmd, protocol::kArmMovePose);
  EXPECT_EQ(result.request_source, protocol::kSourceHost);
  EXPECT_EQ(result.result, protocol::kResultRejected);
  EXPECT_EQ(result.reason, 7U);
  EXPECT_EQ(result.fault_source, 4U);
  EXPECT_EQ(result.diag_code, 2U);
}

TEST(Protocol, TopCommandsAndExactExecutionLayout)
{
  for(const auto cmd:{protocol::kArmTopPickHold,protocol::kArmTopPickPlaceLeft,protocol::kArmTopPickPlaceRight,
    uint8_t{0x16},uint8_t{0x17},uint8_t{0x18}}) {
    const auto frame=protocol::make_arm_execution(42,cmd,.31f,0,-.04f,.15f);
    EXPECT_EQ(frame.sequence,42);EXPECT_EQ(frame.command,cmd);ASSERT_EQ(frame.payload.size(),16u);
    std::vector<uint8_t> expected;
    for(float v:{.31f,0.f,-.04f,.15f}) {append_float(&expected,v);}
    EXPECT_EQ(frame.payload,expected);
  }
  protocol::Frame frame;frame.source=protocol::kSourceMcu;frame.target=protocol::kTargetArm;
  frame.command=protocol::kArmExecution;append_u32(&frame.payload,123);
  frame.payload.insert(frame.payload.end(),{42,0x0C,protocol::kSourceHost,1,9,16,2,0});
  append_float(&frame.payload,.5f);protocol::ArmExecution execution;
  ASSERT_TRUE(protocol::decode_arm_execution(frame,&execution));EXPECT_EQ(execution.tick_ms,123u);
  EXPECT_EQ(execution.request_seq,42);EXPECT_EQ(execution.step,9);EXPECT_EQ(execution.holding,2);
  EXPECT_FLOAT_EQ(execution.progress,.5f);
  frame.payload.push_back(0);EXPECT_FALSE(protocol::decode_arm_execution(frame,&execution));
}

TEST(Protocol, StandalonePlacementCarriesOnlyMeasuredLift)
{
  for(const auto cmd:{protocol::kArmPlaceLeft,protocol::kArmPlaceRight}) {
    const auto frame=protocol::make_arm_execution(42,cmd,9.f,8.f,7.f,.15f);
    std::vector<uint8_t> expected;append_float(&expected,.15f);
    EXPECT_EQ(frame.command,cmd);EXPECT_EQ(frame.payload,expected);
  }
}

TEST(Protocol, ExternalReleaseHasTcpThenMeasuredLiftInAllThreeCommands)
{
  for(const auto cmd:{protocol::kArmTopPlaceFromHold,protocol::kArmTopPlaceFromLeft,protocol::kArmTopPlaceFromRight}) {
    const auto frame=protocol::make_arm_execution(42,cmd,.31f,-.07f,-.04f,.458f);
    std::vector<uint8_t> expected;
    for(float value:{.31f,-.07f,-.04f,.458f}) {append_float(&expected,value);}
    EXPECT_EQ(frame.target,protocol::kTargetArm);EXPECT_EQ(frame.command,cmd);
    ASSERT_EQ(frame.payload.size(),16u);EXPECT_EQ(frame.payload,expected);
  }
}
