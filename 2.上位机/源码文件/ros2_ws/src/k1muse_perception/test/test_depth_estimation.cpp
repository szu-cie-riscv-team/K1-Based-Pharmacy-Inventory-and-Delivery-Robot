#include <limits>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

#include "depth_test_data.hpp"
#include "k1muse_perception/depth_estimation.hpp"
#include "k1muse_perception/yolo_postprocess.hpp"

using namespace k1muse_perception;

TEST(DepthGeometry, PaddedRowsPixelWidthsAndBothByteOrders)
{
  for (bool floating : {false, true}) {
    for (bool big : {false, true}) {
      auto image = depth_test::image(9, 7, 0.0, floating, big);
      depth_test::set_depth(image, 7, 4, 1.234);
      depth_test::set_depth(image, 2, 6, 0.678);
      DepthImageView view;
      std::string error;
      ASSERT_TRUE(make_depth_view(image, view, error)) << error;
      EXPECT_NEAR(view.at(7, 4), 1.234, 1e-6);
      EXPECT_NEAR(view.at(2, 6), 0.678, 1e-6);
      EXPECT_EQ(view.at(6, 4), 0.0);
    }
  }
}

TEST(DepthGeometry, InvalidLayoutsEncodingsAndBoxes)
{
  auto image = depth_test::image();
  DepthImageView view;
  std::string error;
  image.encoding = "rgb8";
  EXPECT_FALSE(make_depth_view(image, view, error));
  EXPECT_EQ(error, "invalid_encoding");
  image.encoding = "16UC1";
  image.step = 1;
  EXPECT_FALSE(make_depth_view(image, view, error));
  image = depth_test::image();
  image.data.pop_back();
  EXPECT_FALSE(make_depth_view(image, view, error));
  DepthRoi roi;
  auto box = depth_test::detection(-1, 1, 4, 4).bbox;
  ASSERT_TRUE(make_depth_roi(box, 9, 7, roi));
  EXPECT_EQ(roi.x1, 0U);
  EXPECT_EQ(roi.x2, 1U);
  EXPECT_EQ(roi.y2, 3U);
  box.center.position.x = -20;
  EXPECT_FALSE(make_depth_roi(box, 9, 7, roi));
  box = depth_test::detection().bbox;
  box.center.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(make_depth_roi(box, 9, 7, roi));
  box = depth_test::detection().bbox;
  box.center.theta = 0.1;
  EXPECT_FALSE(make_depth_roi(box, 9, 7, roi));
}

TEST(DepthMean, InvalidCentreUsesValidNeighboursAndNoSinglePixelRescue)
{
  auto image = depth_test::image(9, 7, 0.0, true);
  depth_test::set_depth(image, 3, 3, 0.8);
  depth_test::set_depth(image, 5, 3, 1.0);
  depth_test::set_depth(image, 4, 2, 1.2);
  depth_test::set_depth(image, 4, 4, std::numeric_limits<float>::quiet_NaN());
  depth_test::set_depth(image, 3, 2, std::numeric_limits<float>::infinity());
  depth_test::set_depth(image, 5, 2, 4.0);
  depth_test::set_depth(image, 5, 4, -1.0);
  DepthImageView view;
  DepthRoi roi;
  std::string error;
  ASSERT_TRUE(make_depth_view(image, view, error));
  ASSERT_TRUE(make_depth_roi(depth_test::detection().bbox, 9, 7, roi));
  DepthScratch scratch;
  const auto result = depth_center_mean(view, roi, {}, scratch);
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.valid_count, 3U);
  EXPECT_EQ(result.sampled_count, 25U);
  EXPECT_NEAR(result.depth_m, 1.0, 1e-7);
  EXPECT_EQ(result.u, 4.0);
  EXPECT_EQ(result.v, 3.0);
  depth_test::set_depth(image, 3, 3, 0.0);
  depth_test::set_depth(image, 5, 3, 0.0);
  EXPECT_FALSE(depth_center_mean(view, roi, {}, scratch).valid);
  EXPECT_TRUE(scratch.samples.empty());
}

TEST(DepthMean, ClippedWindowCountsPixelsOnceAndExposesMixedDepthBias)
{
  auto image = depth_test::image(9, 7, 1.0);
  DepthImageView view;
  DepthRoi roi;
  std::string error;
  ASSERT_TRUE(make_depth_view(image, view, error));
  ASSERT_TRUE(make_depth_roi(depth_test::detection(0, 0, 4, 4).bbox, 9, 7, roi));
  DepthScratch scratch;
  auto result = depth_center_mean(view, roi, {}, scratch);
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.sampled_count, 4U);
  ASSERT_TRUE(make_depth_roi(depth_test::detection(0, 0, 1, 1).bbox, 9, 7, roi));
  result = depth_center_mean(view, roi, {}, scratch);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.sampled_count, 1U);
  ASSERT_TRUE(make_depth_roi(depth_test::detection().bbox, 9, 7, roi));
  depth_test::set_depth(image, 4, 3, 2.0);
  result = depth_center_mean(view, roi, {}, scratch);
  EXPECT_NEAR(result.depth_m, 1.04, 1e-12);
}

TEST(DepthMedian, CentralHoleAndOutlierDoNotReplaceTheBoxWithBackground)
{
  auto image=depth_test::image(41,41,1.8);
  for(uint32_t y=10;y<=30;++y) for(uint32_t x=10;x<=30;++x) {
    depth_test::set_depth(image,x,y,.25);
  }
  for(uint32_t y=18;y<=22;++y) for(uint32_t x=18;x<=22;++x) {
    depth_test::set_depth(image,x,y,0);
  }
  depth_test::set_depth(image,15,15,1.5);
  DepthImageView view;DepthRoi roi;std::string error;DepthScratch scratch;
  ASSERT_TRUE(make_depth_view(image,view,error));
  ASSERT_TRUE(make_depth_roi(depth_test::detection(20,20,40,40).bbox,41,41,roi));
  EXPECT_FALSE(depth_center_mean(view,roi,{},scratch).valid);
  const auto result=depth_roi_median(view,roi,{},scratch);
  ASSERT_TRUE(result.valid);EXPECT_LE(result.sampled_count,441U);
  EXPECT_NEAR(result.depth_m,.25,1e-6);
  EXPECT_EQ(result.u,20);EXPECT_EQ(result.v,20);
  image=depth_test::image(41,41,0);
  ASSERT_TRUE(make_depth_view(image,view,error));
  EXPECT_FALSE(depth_roi_median(view,roi,{},scratch).valid);
}

TEST(DepthMedian, SamplingIsBoundedAndClippedRegionsDoNotDuplicatePixels)
{
  auto image=depth_test::image(640,360,.4);
  DepthImageView view;DepthRoi roi;std::string error;DepthScratch scratch;
  ASSERT_TRUE(make_depth_view(image,view,error));
  ASSERT_TRUE(make_depth_roi(depth_test::detection(320,180,640,360).bbox,640,360,roi));
  EXPECT_EQ(depth_roi_median(view,roi,{},scratch).sampled_count,441U);
  ASSERT_TRUE(make_depth_roi(depth_test::detection(0,0,1,1).bbox,640,360,roi));
  const auto result=depth_roi_median(view,roi,{},scratch);
  EXPECT_EQ(result.sampled_count,1U);EXPECT_EQ(result.valid_count,1U);
  EXPECT_FALSE(result.valid);
}

TEST(DepthGeometry, C08InverseLetterboxAddressesFullRgbDepthWithoutRescaling)
{
  LetterboxMetadata metadata{640, 480, 320, 320, 320, 240, 0, 40, 0.5F};
  PostprocessConfig config;
  config.labels = {"box"};
  const auto boxes = make_detections({{160, 160, 50, 100, 0, 0.9F}}, metadata, config);
  ASSERT_EQ(boxes.size(), 1U);
  DepthRoi roi;
  ASSERT_TRUE(make_depth_roi(boxes[0].bbox, 640, 480, roi));
  EXPECT_EQ(roi.x1, 270U);
  EXPECT_EQ(roi.y1, 140U);
  EXPECT_EQ(roi.x2, 370U);
  EXPECT_EQ(roi.y2, 340U);
  auto image = depth_test::image(640, 480, 0.0);
  for (uint32_t v = 238; v <= 242; ++v) {
    for (uint32_t u = 318; u <= 322; ++u) {
      depth_test::set_depth(image, u, v, 1.25);
    }
  }
  DepthImageView view;
  std::string error;
  ASSERT_TRUE(make_depth_view(image, view, error));
  DepthScratch scratch;
  const auto result = depth_center_mean(view, roi, {}, scratch);
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.u, 320.0);
  EXPECT_EQ(result.v, 240.0);
  EXPECT_EQ(result.depth_m, 1.25);
}

TEST(DepthWeighted, PinnedUpstreamGoldenDepthsAndSmallSampleMedian)
{
  // Generated from the pinned upstream Python functions with NumPy float32
  // input. Unique mixed depths avoid NumPy's unspecified equal-depth sort ties.
  const double expected[] = {1.0, 0.6937061297482645, 0.8487057377265407};
  DepthScratch scratch;
  for (int mode = 0; mode < 3; ++mode) {
    auto image = depth_test::image(9, 7, 0.0, true);
    for (uint32_t v = 0; v < 6; ++v) {
      for (uint32_t u = 0; u < 8; ++u) {
        const size_t index = v * 8 + u;
        double z = mode == 0 ? 1.0 :
          (mode == 1 ? 0.65 + u * 0.004 + v * 0.011 : 0.7 + index * 0.006);
        if (mode == 1 && index % 11 == 0) {z = 1.65 + (index / 11) * 0.06;}
        depth_test::set_depth(image, u, v, z);
      }
    }
    DepthImageView view;
    DepthRoi roi;
    std::string error;
    ASSERT_TRUE(make_depth_view(image, view, error));
    ASSERT_TRUE(make_depth_roi(depth_test::detection().bbox, 9, 7, roi));
    const auto result = depth_yolo_weighted(view, roi, {}, scratch);
    ASSERT_TRUE(result.valid);
    EXPECT_EQ(result.sampled_count, 48U);
    EXPECT_NEAR(result.depth_m, expected[mode], 1e-10);
    EXPECT_GE(result.u, 0.0);
    EXPECT_LT(result.u, 8.0);
    EXPECT_GE(result.v, 0.0);
    EXPECT_LT(result.v, 6.0);
  }
  auto image = depth_test::image(9, 7, 0.0, true);
  depth_test::set_depth(image, 1, 1, 0.8);
  depth_test::set_depth(image, 6, 4, 1.0);
  depth_test::set_depth(image, 2, 2, 1.4);
  DepthImageView view;
  DepthRoi roi;
  std::string error;
  ASSERT_TRUE(make_depth_view(image, view, error));
  ASSERT_TRUE(make_depth_roi(depth_test::detection().bbox, 9, 7, roi));
  const auto result = depth_yolo_weighted(view, roi, {}, scratch);
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.depth_m, 1.0);
  EXPECT_EQ(result.u, 6.0);
  EXPECT_EQ(result.v, 4.0);
  // Four samples exercise the upstream weighted-percentile fallback.
  depth_test::set_depth(image, 7, 5, 1.9);
  const auto fallback = depth_yolo_weighted(view, roi, {}, scratch);
  ASSERT_TRUE(fallback.valid);
  EXPECT_NEAR(fallback.depth_m, 1.1072464406126417, 1e-10);
  depth_test::set_depth(image, 7, 5, 0.0);
  depth_test::set_depth(image, 6, 4, 0.0);
  EXPECT_FALSE(depth_yolo_weighted(view, roi, {}, scratch).valid);
}

TEST(DepthGeometry, CalibrationAndRepresentativePixelUndistortion)
{
  auto info = depth_test::info();
  std::string error;
  ASSERT_TRUE(valid_depth_calibration(info, error));
  geometry_msgs::msg::Point point;
  ASSERT_TRUE(project_depth(info, 8, 6, 1.5, point));
  EXPECT_DOUBLE_EQ(point.x, 0.06);
  EXPECT_DOUBLE_EQ(point.y, 0.0375);
  // Independent forward distortion of a known normalized ray.
  const double x = 0.2, y = -0.1;
  info.d[0] = 0.1;
  const double radial = 1 + info.d[0] * (x * x + y * y);
  ASSERT_TRUE(
    project_depth(
      info, info.k[2] + info.k[0] * x * radial,
      info.k[5] + info.k[4] * y * radial, 1.5, point));
  EXPECT_NEAR(point.x, x * 1.5, 1e-10);
  EXPECT_NEAR(point.y, y * 1.5, 1e-10);
  info.distortion_model = "equidistant";
  EXPECT_FALSE(valid_depth_calibration(info, error));
  info = depth_test::info();
  info.k[0] = 0;
  EXPECT_FALSE(valid_depth_calibration(info, error));
  info = depth_test::info();
  info.d[0] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(valid_depth_calibration(info, error));
  DepthConfig config;
  config.center_window_size = 4;
  EXPECT_FALSE(valid_depth_config(config, error));
  config = {};
  config.min_valid_count = 0;
  EXPECT_FALSE(valid_depth_config(config, error));
  config = {};
  config.max_depth_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(valid_depth_config(config, error));
}
