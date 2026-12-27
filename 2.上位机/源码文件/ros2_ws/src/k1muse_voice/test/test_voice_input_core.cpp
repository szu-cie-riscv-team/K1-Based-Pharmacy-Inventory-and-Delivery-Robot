#include "k1muse_voice/voice_input_core.hpp"

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

std::vector<int16_t> frame(const int16_t value)
{
  return std::vector<int16_t>(4U, value);
}

TEST(UtteranceBuffer, PreservesBoundedPreRollAndCompletesSpeech)
{
  k1muse_voice::UtteranceBuffer buffer(4U, 2U, 40U);
  EXPECT_EQ(
    buffer.push(frame(1), false, false, false).event,
    k1muse_voice::SegmentEvent::kNone);
  EXPECT_EQ(
    buffer.push(frame(2), false, false, false).event,
    k1muse_voice::SegmentEvent::kNone);
  EXPECT_EQ(
    buffer.push(frame(3), true, true, false).event,
    k1muse_voice::SegmentEvent::kNone);
  EXPECT_EQ(
    buffer.push(frame(4), false, true, false).event,
    k1muse_voice::SegmentEvent::kNone);
  const auto completed = buffer.push(frame(5), false, false, true);
  ASSERT_EQ(completed.event, k1muse_voice::SegmentEvent::kReady);
  ASSERT_EQ(completed.samples.size(), 16U);
  EXPECT_EQ(completed.samples[0], 2);
  EXPECT_EQ(completed.samples[4], 3);
  EXPECT_EQ(completed.samples[8], 4);
  EXPECT_EQ(completed.samples[12], 5);
}

TEST(UtteranceBuffer, DropsOverlongSpeechAndCanStartAgain)
{
  k1muse_voice::UtteranceBuffer buffer(4U, 1U, 8U);
  EXPECT_EQ(
    buffer.push(frame(1), true, true, false).event,
    k1muse_voice::SegmentEvent::kNone);
  EXPECT_EQ(
    buffer.push(frame(2), false, true, false).event,
    k1muse_voice::SegmentEvent::kNone);
  EXPECT_EQ(
    buffer.push(frame(3), false, true, false).event,
    k1muse_voice::SegmentEvent::kDroppedTooLong);
  EXPECT_EQ(
    buffer.push(frame(4), true, true, false).event,
    k1muse_voice::SegmentEvent::kNone);
  const auto completed = buffer.push(frame(5), false, false, true);
  EXPECT_EQ(completed.event, k1muse_voice::SegmentEvent::kReady);
  EXPECT_EQ(completed.samples.size(), 8U);
}

TEST(UtteranceBuffer, ResetDiscardsInterruptedSpeechAndPreRoll)
{
  k1muse_voice::UtteranceBuffer buffer(4U, 2U, 40U);
  buffer.push(frame(1), false, false, false);
  buffer.push(frame(2), true, true, false);
  buffer.reset();
  EXPECT_EQ(
    buffer.push(frame(3), false, false, true).event,
    k1muse_voice::SegmentEvent::kNone);
  buffer.push(frame(4), true, true, false);
  const auto completed = buffer.push(frame(5), false, false, true);
  ASSERT_EQ(completed.event, k1muse_voice::SegmentEvent::kReady);
  EXPECT_EQ(completed.samples, (std::vector<int16_t>{3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5}));
}

TEST(UtteranceBuffer, RejectsWrongFrameSize)
{
  k1muse_voice::UtteranceBuffer buffer(4U, 1U, 8U);
  EXPECT_THROW(
    buffer.push(std::vector<int16_t>(3U), false, false, false),
    std::invalid_argument);
}

TEST(SenseVoiceText, RemovesMetadataAndNormalizesWhitespace)
{
  EXPECT_EQ(
    k1muse_voice::clean_sensevoice_text(
      "  <|zh|><|NEUTRAL|>  去   厨房\n"),
    "去 厨房");
  EXPECT_EQ(k1muse_voice::clean_sensevoice_text("<|Speech|>"), "");
  EXPECT_EQ(
    k1muse_voice::clean_sensevoice_text("保留 <普通文本> 内容"),
    "保留 <普通文本> 内容");
}

TEST(VadThresholds, RequireFiniteOrderedProbabilities)
{
  EXPECT_TRUE(k1muse_voice::valid_vad_thresholds(0.5, 0.35));
  EXPECT_FALSE(k1muse_voice::valid_vad_thresholds(0.5, 0.5));
  EXPECT_FALSE(k1muse_voice::valid_vad_thresholds(1.1, 0.35));
  EXPECT_FALSE(k1muse_voice::valid_vad_thresholds(0.5, 0.0));
  EXPECT_FALSE(
    k1muse_voice::valid_vad_thresholds(
      std::numeric_limits<double>::quiet_NaN(), 0.35));
}

}  // namespace
