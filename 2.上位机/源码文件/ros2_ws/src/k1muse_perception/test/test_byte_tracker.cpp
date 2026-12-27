#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "k1muse_perception/byte_tracker.hpp"

namespace k1muse_perception
{
namespace
{
using Array = vision_msgs::msg::Detection2DArray;
using Detection = vision_msgs::msg::Detection2D;

Detection box(double x, double score = 0.9, const std::string & label = "red_box")
{
  Detection result;
  result.bbox.center.position.x = x;
  result.bbox.center.position.y = 100;
  result.bbox.size_x = 40;
  result.bbox.size_y = 50;
  vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
  hypothesis.hypothesis.class_id = label;
  hypothesis.hypothesis.score = score;
  result.results.push_back(hypothesis);
  return result;
}

Array frame(int64_t milliseconds, std::vector<Detection> detections = {})
{
  Array result;
  result.header.stamp.sec = milliseconds / 1000;
  result.header.stamp.nanosec = (milliseconds % 1000) * 1000000;
  result.header.frame_id = "camera_color_optical_frame";
  result.detections = std::move(detections);
  for (auto & detection : result.detections) {detection.header = result.header;}
  return result;
}

class ByteTrackerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string error;
    ASSERT_TRUE(tracker.configure({0.4F, 0.4F, 0.8F, 30, 100}, error)) << error;
  }
  Array update(int64_t ms, std::vector<Detection> boxes = {})
  {
    auto result = frame(ms, std::move(boxes));
    tracker.update(result, 640, 360);
    return result;
  }
  ByteTracker tracker;
};

TEST_F(ByteTrackerTest, KeepsIdentityAndPublishesMeasuredBoxRatherThanKalmanPrediction)
{
  auto first = update(1000, {box(100)});
  ASSERT_EQ(first.detections.size(), 1U);
  const auto id = first.detections[0].id;
  auto moved = frame(1167, {box(108, 0.3)});
  moved.detections[0].bbox.size_x = 47;
  const auto original = moved;
  tracker.update(moved, 640, 360);
  ASSERT_EQ(moved.detections.size(), 1U);
  EXPECT_EQ(moved.detections[0].id, id);
  moved.detections[0].id.clear();
  EXPECT_EQ(moved, original);
}

TEST_F(ByteTrackerTest, ReorderedDetectionsAndOverlappingClassesKeepSeparateIds)
{
  const auto first = update(1000, {box(100), box(200), box(100, 0.9, "bottle")});
  ASSERT_EQ(first.detections.size(), 3U);
  const auto second = update(1167, {box(202), box(102, 0.9, "bottle"), box(102)});
  ASSERT_EQ(second.detections.size(), 3U);
  EXPECT_EQ(second.detections[0].id, first.detections[1].id);
  EXPECT_EQ(second.detections[1].id, first.detections[2].id);
  EXPECT_EQ(second.detections[2].id, first.detections[0].id);
}

TEST_F(ByteTrackerTest, TenMissedFramesDoNotPublishPredictionsOrBreakRecoveredId)
{
  const auto first = update(1000, {box(100)});
  ASSERT_EQ(first.detections.size(), 1U);
  for (int i = 1; i <= 10; ++i) {
    EXPECT_TRUE(update(1000 + i * 167).detections.empty());
    EXPECT_EQ(tracker.track_count(), 1U);
  }
  const auto returned = update(1000 + 11 * 167, {box(101)});
  ASSERT_EQ(returned.detections.size(), 1U);
  EXPECT_EQ(returned.detections[0].id, first.detections[0].id);
}

TEST_F(ByteTrackerTest, LowScoresContinueExistingTracksButDoNotCreateNewOnes)
{
  EXPECT_TRUE(update(1000, {box(100, 0.3)}).detections.empty());
  EXPECT_EQ(tracker.track_count(), 0U);
  EXPECT_TRUE(update(1167, {box(100)}).detections.empty());  // Confirm after the first frame.
  auto confirmed = update(1334, {box(101)});
  ASSERT_EQ(confirmed.detections.size(), 1U);
  auto low = update(1501, {box(102, 0.3)});
  ASSERT_EQ(low.detections.size(), 1U);
  EXPECT_EQ(low.detections[0].id, confirmed.detections[0].id);
}

TEST_F(ByteTrackerTest, LostTrackRequiresHighScoreAssociationToReactivate)
{
  const auto first = update(1000, {box(100)});
  ASSERT_EQ(first.detections.size(), 1U);
  EXPECT_TRUE(update(1167).detections.empty());
  EXPECT_TRUE(update(1334, {box(101, 0.3)}).detections.empty());
  const auto returned = update(1501, {box(101)});
  ASSERT_EQ(returned.detections.size(), 1U);
  EXPECT_EQ(returned.detections[0].id, first.detections[0].id);
}

TEST_F(ByteTrackerTest, LateClassIsConfirmedInsteadOfTreatingItsFirstImageAsSessionStart)
{
  update(1000, {box(100)});
  auto second = update(1167, {box(100), box(200, 0.9, "bottle")});
  ASSERT_EQ(second.detections.size(), 1U);
  const auto third = update(1334, {box(100), box(200, 0.9, "bottle")});
  EXPECT_EQ(third.detections.size(), 2U);
}

TEST_F(ByteTrackerTest, RepeatedOrOutOfOrderImagesDoNotAdvanceTrackerOrCreateIds)
{
  const auto first = update(1000, {box(100)});
  ASSERT_EQ(first.detections.size(), 1U);
  EXPECT_TRUE(update(1000, {box(300)}).detections.empty());
  EXPECT_TRUE(update(999, {box(300)}).detections.empty());
  auto second = update(1167, {box(101)});
  ASSERT_EQ(second.detections.size(), 1U);
  EXPECT_EQ(second.detections[0].id, first.detections[0].id);
}

TEST_F(ByteTrackerTest, LostTrackEventuallyExpiresAndReappearingObjectGetsNewIdentity)
{
  std::string error;
  ASSERT_TRUE(tracker.configure({0.4F, 0.4F, 0.8F, 10, 100}, error));
  const auto first = update(1000, {box(100)});
  ASSERT_EQ(first.detections.size(), 1U);
  for (int i = 1; i <= 13; ++i) {update(1000 + i * 167);}
  EXPECT_EQ(tracker.track_count(), 0U);
  EXPECT_TRUE(update(3500, {box(100)}).detections.empty());
  const auto returned = update(3667, {box(101)});
  ASSERT_EQ(returned.detections.size(), 1U);
  EXPECT_NE(returned.detections[0].id, first.detections[0].id);
}

TEST_F(ByteTrackerTest, GlobalCapacityEvictsLostTracksRatherThanMatchedMeasurements)
{
  std::string error;
  ASSERT_TRUE(tracker.configure({0.4F, 0.4F, 0.8F, 30, 2}, error));
  const auto first = update(1000, {box(100), box(200)});
  ASSERT_EQ(first.detections.size(), 2U);
  const auto second = update(1167, {box(101), box(300, 0.9, "bottle")});
  ASSERT_EQ(second.detections.size(), 1U);
  EXPECT_EQ(second.detections[0].id, first.detections[0].id);
  EXPECT_LE(tracker.track_count(), 2U);
  const auto third = update(1334, {box(102), box(301, 0.9, "bottle")});
  ASSERT_EQ(third.detections.size(), 2U);
  EXPECT_EQ(third.detections[0].id, first.detections[0].id);
  EXPECT_LE(tracker.track_count(), 2U);
}

TEST_F(ByteTrackerTest, GeometryAndSessionChangesClearAssociationsWithoutReusingIds)
{
  const auto first = update(1000, {box(100)});
  ASSERT_EQ(first.detections.size(), 1U);
  auto changed = frame(1167, {box(100)});
  tracker.update(changed, 320, 240);
  ASSERT_EQ(changed.detections.size(), 1U);
  EXPECT_NE(changed.detections[0].id, first.detections[0].id);
  tracker.clear();
  EXPECT_EQ(tracker.track_count(), 0U);
  const auto restarted = update(1334, {box(100)});
  ASSERT_EQ(restarted.detections.size(), 1U);
  EXPECT_NE(restarted.detections[0].id, changed.detections[0].id);
}

TEST(ByteTrackerConfiguration, RejectsInvalidThresholdsBufferAndCapacity)
{
  ByteTracker tracker;
  ByteTrackerConfig config;
  std::string error;
  config.track_threshold = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(tracker.configure(config, error));
  config = {}; config.new_track_threshold = 0.1F;
  EXPECT_FALSE(tracker.configure(config, error));
  config = {}; config.match_threshold = 1.1F;
  EXPECT_FALSE(tracker.configure(config, error));
  config = {}; config.lost_buffer_frames = 9;
  EXPECT_FALSE(tracker.configure(config, error));
  config = {}; config.capacity = 0;
  EXPECT_FALSE(tracker.configure(config, error));
}

}  // namespace
}  // namespace k1muse_perception
