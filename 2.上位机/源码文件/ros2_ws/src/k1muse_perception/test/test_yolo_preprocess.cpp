#include <gtest/gtest.h>

#include <opencv2/core/mat.hpp>

#include "k1muse_perception/yolo_preprocess.hpp"

namespace k1muse_perception
{
TEST(YoloPreprocess, LetterboxesAndConvertsRgbToNchw)
{
  cv::Mat source(1, 2, CV_8UC3);
  source.at<cv::Vec3b>(0, 0) = cv::Vec3b(10, 20, 30);
  source.at<cv::Vec3b>(0, 1) = cv::Vec3b(40, 50, 60);
  PreprocessConfig config;
  config.input_width = 4;
  config.input_height = 4;
  config.padding_value = 114;
  config.normalize_scale = 1.0F;
  PreprocessedImage result;
  std::string error;

  ASSERT_TRUE(preprocess_rgb8(source, config, result, error)) << error;
  EXPECT_EQ(result.letterbox.resized_width, 4);
  EXPECT_EQ(result.letterbox.resized_height, 2);
  EXPECT_EQ(result.letterbox.left, 0);
  EXPECT_EQ(result.letterbox.top, 1);
  EXPECT_FLOAT_EQ(result.letterbox.scale, 2.0F);
  ASSERT_EQ(result.tensor.size(), 48U);

  // Pixel (0, 1) is the first resized source pixel. Plane size is 16.
  EXPECT_FLOAT_EQ(result.tensor[4], 10.0F);
  EXPECT_FLOAT_EQ(result.tensor[16 + 4], 20.0F);
  EXPECT_FLOAT_EQ(result.tensor[32 + 4], 30.0F);
  EXPECT_FLOAT_EQ(result.tensor[0], 114.0F);
}

TEST(YoloPreprocess, ReusesBuffersAndRefreshesPixels)
{
  cv::Mat source(2, 4, CV_8UC3, cv::Scalar(10, 20, 30));
  PreprocessConfig config;
  config.input_width = config.input_height = 4;
  config.normalize_scale = 1.0F;
  PreprocessedImage result;
  std::string error;
  ASSERT_TRUE(preprocess_rgb8(source, config, result, error)) << error;
  const auto * tensor = result.tensor.data();
  const auto * letterboxed = result.letterboxed.data;

  source.setTo(cv::Scalar(40, 50, 60));
  ASSERT_TRUE(preprocess_rgb8(source, config, result, error)) << error;
  EXPECT_EQ(result.tensor.data(), tensor);
  EXPECT_EQ(result.letterboxed.data, letterboxed);
  EXPECT_FLOAT_EQ(result.tensor[4], 40.0F);
  EXPECT_FLOAT_EQ(result.tensor[20], 50.0F);
  EXPECT_FLOAT_EQ(result.tensor[36], 60.0F);

  cv::Mat portrait(4, 2, CV_8UC3, cv::Scalar(70, 80, 90));
  ASSERT_TRUE(preprocess_rgb8(portrait, config, result, error)) << error;
  EXPECT_EQ(result.tensor.data(), tensor);
  EXPECT_EQ(result.letterboxed.data, letterboxed);
  EXPECT_FLOAT_EQ(result.tensor[4], 114.0F);  // Old content becomes padding.
  EXPECT_FLOAT_EQ(result.tensor[5], 70.0F);
}

TEST(YoloPreprocess, RejectsNonRgbMatrix)
{
  cv::Mat mono(2, 2, CV_8UC1);
  PreprocessedImage result;
  std::string error;
  EXPECT_FALSE(preprocess_rgb8(mono, PreprocessConfig{}, result, error));
  EXPECT_FALSE(error.empty());
}

}  // namespace k1muse_perception
