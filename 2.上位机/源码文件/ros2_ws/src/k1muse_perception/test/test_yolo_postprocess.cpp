#include <gtest/gtest.h>

#include <limits>

#include "k1muse_perception/yolo_postprocess.hpp"

namespace k1muse_perception
{
namespace
{
struct DflFixture
{
  std::array<std::vector<float>, 9> storage;
  std::array<YoloDflOutput, 9> outputs;

  DflFixture()
  {
    const std::array<int, 3> channels{64, 80, 1};
    for (size_t index = 0; index < outputs.size(); ++index) {
      const int grid = 320 / (8 << (index / 3U));
      storage[index].resize(static_cast<size_t>(channels[index % 3U] * grid * grid), 0.0F);
      outputs[index] = {storage[index].data(), {1, channels[index % 3U], grid, grid}};
    }
  }

  void add_box(size_t branch, int x, int y)
  {
    const int grid = 320 / (8 << branch);
    const size_t anchors = static_cast<size_t>(grid * grid);
    const size_t anchor = static_cast<size_t>(y * grid + x);
    // Distances left/top/right/bottom = 1/2/3/4 grid cells. Large logits also
    // test stable softmax: directly exponentiating 1000 would overflow.
    for (size_t side = 0; side < 4U; ++side) {
      storage[branch * 3U][(side * 16U + side + 1U) * anchors + anchor] = 1000.0F;
    }
    storage[branch * 3U + 1U][7U * anchors + anchor] = 0.8F;
    storage[branch * 3U + 2U][anchor] = 1.2F;
  }
};
}  // namespace

TEST(YoloPostprocess, DecodesDflAtAllThreeStridesWithoutMultiplyingScoreSum)
{
  DflFixture fixture;
  for (size_t branch = 0; branch < 3U; ++branch) {
    fixture.add_box(branch, 4, 5);
  }
  std::vector<DetectionCandidate> candidates;
  std::string error;
  ASSERT_TRUE(decode_yolov8_dfl_9outputs(fixture.outputs, 320, 320, 0.25F, candidates, error));
  ASSERT_EQ(candidates.size(), 3U);
  for (size_t branch = 0; branch < 3U; ++branch) {
    const float stride = static_cast<float>(8 << branch);
    EXPECT_FLOAT_EQ(candidates[branch].center_x, 5.5F * stride);
    EXPECT_FLOAT_EQ(candidates[branch].center_y, 6.5F * stride);
    EXPECT_FLOAT_EQ(candidates[branch].width, 4.0F * stride);
    EXPECT_FLOAT_EQ(candidates[branch].height, 6.0F * stride);
    EXPECT_FLOAT_EQ(candidates[branch].score, 0.8F);
    EXPECT_EQ(candidates[branch].class_index, 7);
  }
}

TEST(YoloPostprocess, RejectsWrongDflShapeAndNullTensorBeforeDecoding)
{
  DflFixture fixture;
  fixture.add_box(0, 4, 5);
  std::vector<DetectionCandidate> candidates;
  std::string error;
  fixture.outputs[8].shape[1] = 80;
  EXPECT_FALSE(decode_yolov8_dfl_9outputs(fixture.outputs, 320, 320, 0.25F, candidates, error));
  EXPECT_TRUE(candidates.empty());
  fixture.outputs[8].shape[1] = 1;
  fixture.outputs[8].data = nullptr;
  EXPECT_FALSE(decode_yolov8_dfl_9outputs(fixture.outputs, 320, 320, 0.25F, candidates, error));
}

TEST(YoloPostprocess, SkipsNonfiniteDflLogitsAndBelowThresholdClasses)
{
  DflFixture fixture;
  fixture.add_box(0, 4, 5);
  const size_t anchor = 5U * 40U + 4U;
  fixture.storage[0][anchor] = std::numeric_limits<float>::quiet_NaN();
  std::vector<DetectionCandidate> candidates;
  std::string error;
  ASSERT_TRUE(decode_yolov8_dfl_9outputs(fixture.outputs, 320, 320, 0.25F, candidates, error));
  EXPECT_TRUE(candidates.empty());
  fixture.storage[0][anchor] = 0.0F;
  fixture.storage[1][7U * 1600U + anchor] = 0.1F;
  ASSERT_TRUE(decode_yolov8_dfl_9outputs(fixture.outputs, 320, 320, 0.25F, candidates, error));
  EXPECT_TRUE(candidates.empty());
}

TEST(YoloPostprocess, DecodesRawYoloV8Tensor)
{
  std::vector<float> output(84U * 2U, 0.0F);
  output[0] = 10.0F;
  output[1] = 20.0F;
  output[2] = 12.0F;
  output[3] = 8.0F;
  output[4] = 4.0F;
  output[5] = 6.0F;
  output[6] = 5.0F;
  output[7] = 7.0F;
  output[4U * 2U] = 0.8F;
  output[4U * 2U + 1U] = 0.1F;
  output[5U * 2U] = 0.2F;
  output[5U * 2U + 1U] = 0.9F;
  std::vector<DetectionCandidate> candidates;
  std::string error;

  ASSERT_TRUE(
    decode_yolov8_raw_1x84xn(
      output.data(), {1, 84, 2}, 0.25F, candidates, error)) << error;
  ASSERT_EQ(candidates.size(), 2U);
  EXPECT_EQ(candidates[0].class_index, 0);
  EXPECT_FLOAT_EQ(candidates[0].score, 0.8F);
  EXPECT_EQ(candidates[1].class_index, 1);
  EXPECT_FLOAT_EQ(candidates[1].score, 0.9F);
}

TEST(YoloPostprocess, AppliesClassAwareNmsAndRestoresSourcePixels)
{
  LetterboxMetadata letterbox{2, 1, 4, 4, 4, 2, 0, 1, 2.0F};
  PostprocessConfig config;
  config.confidence_threshold = 0.25F;
  config.nms_iou_threshold = 0.45F;
  config.max_detections = 10;
  config.labels = {"first", "second"};
  std::vector<DetectionCandidate> candidates{
    {2.0F, 2.0F, 2.0F, 2.0F, 0, 0.9F},
    {2.1F, 2.0F, 2.0F, 2.0F, 0, 0.8F},
    {2.0F, 2.0F, 2.0F, 2.0F, 1, 0.7F},
  };

  const auto detections = make_detections(candidates, letterbox, config);
  ASSERT_EQ(detections.size(), 2U);
  EXPECT_EQ(detections[0].results[0].hypothesis.class_id, "first");
  EXPECT_EQ(detections[1].results[0].hypothesis.class_id, "second");
  EXPECT_DOUBLE_EQ(detections[0].bbox.center.position.x, 1.0);
  EXPECT_DOUBLE_EQ(detections[0].bbox.center.position.y, 0.5);
  EXPECT_DOUBLE_EQ(detections[0].bbox.size_x, 1.0);
  EXPECT_DOUBLE_EQ(detections[0].bbox.size_y, 1.0);
}

}  // namespace k1muse_perception
