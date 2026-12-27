#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>
#include "k1muse_perception/cv_perception.hpp"
using namespace k1muse_perception;
TEST(MarkerReader, DetectsBothEndIdsAndEmptyFrame)
{
  CvPerception cv;
  auto empty = cv.process_rgb8(cv::Mat(240, 320, CV_8UC3, cv::Scalar(255,255,255)));
  EXPECT_TRUE(empty.error.empty()); EXPECT_TRUE(empty.markers.empty());
  for (const int id : {0,49}) {
    cv::Mat marker;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    cv::aruco::generateImageMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), id, 120, marker);
#else
    cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), id, 120, marker);
#endif
    cv::Mat gray(200, 200, CV_8UC1, cv::Scalar(255)); marker.copyTo(gray(cv::Rect(40,40,120,120)));
    cv::Mat rgb; cv::cvtColor(gray, rgb, cv::COLOR_GRAY2RGB);
    const auto result = cv.process_rgb8(rgb);
    ASSERT_TRUE(result.error.empty()); ASSERT_EQ(result.markers.size(), 1u);
    EXPECT_EQ(result.markers[0].id, id); EXPECT_NEAR(result.markers[0].corners[0].x, 40, 2);
  }
  EXPECT_EQ(cv.process_rgb8(cv::Mat(10, 10, CV_8UC1)).error, "image_processing_error");
}
