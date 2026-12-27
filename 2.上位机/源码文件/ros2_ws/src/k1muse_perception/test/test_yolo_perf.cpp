#include <chrono>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "k1muse_perception/yolo_detector_node.hpp"

namespace k1muse_perception
{

// Access only existing node state; no test backend, publisher, or statistics library.
class YoloPerfTestAccess
{
public:
  static void start(YoloDetectorNode & node, std::chrono::steady_clock::time_point time)
  {
    node.perf_window_ = {};
    node.perf_window_.started = time;
  }

  static void record(YoloDetectorNode & node, const YoloFrameTiming & timing, bool success)
  {
    if (node.record_perf(timing, success)) {node.report_perf(timing.finished_at, false);}
  }

  static void report(YoloDetectorNode & node, const YoloFrameTiming & timing,
    const vision_msgs::msg::Detection2DArray & current, const std::string & error = {})
  {
    if (node.record_perf(timing, error.empty())) {
      node.report_perf(timing.finished_at, false, &current, error);
    }
  }

  static void expect_counts(const YoloDetectorNode & node, uint64_t frames, uint64_t failed)
  {
    EXPECT_EQ(node.perf_window_.frames, frames);
    EXPECT_EQ(node.perf_window_.failed, failed);
  }

  static auto started(const YoloDetectorNode & node)
  {
    return node.perf_window_.started;
  }

  static void arm(YoloDetectorNode & node)
  {
    node.enable_perf_stats_ = true;
    node.inference_enabled_ = true;
  }

  static void disable(YoloDetectorNode & node)
  {
    node.disable_inference();
    EXPECT_FALSE(node.inference_enabled_);
    EXPECT_FALSE(node.image_subscription_);
  }
};

class YoloPerfTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(YoloPerfTest, StartupSwitchIsBooleanDefaultOffAndReadOnly)
{
  YoloDetectorNode default_node;
  EXPECT_TRUE(default_node.get_parameter("use_tracker").as_bool());
  EXPECT_FALSE(default_node.get_parameter("enable_perf_stats").as_bool());
  EXPECT_FALSE(default_node.set_parameter(rclcpp::Parameter("enable_perf_stats", true)).successful);
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("enable_perf_stats", true)});
  YoloDetectorNode enabled_node(options);
  EXPECT_TRUE(enabled_node.get_parameter("enable_perf_stats").as_bool());
  EXPECT_FALSE(
    enabled_node.set_parameter(
      rclcpp::Parameter(
        "enable_perf_stats",
        false)).successful);
}

TEST_F(YoloPerfTest, ActualWindowAndSuccessOnlyAverages)
{
  YoloDetectorNode node;
  const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(1));
  YoloPerfTestAccess::start(node, start);
  YoloPerfTestAccess::record(
    node, {1500000, 2500000, 500000, start + std::chrono::seconds(4)},
    true);
  // Failed frame values must not contaminate means.
  YoloPerfTestAccess::record(
    node, {90000000, 90000000, 90000000,
      start + std::chrono::milliseconds(4900)}, false);
  YoloPerfTestAccess::expect_counts(node, 1, 1);
  const auto finish = start + std::chrono::milliseconds(5250);
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::record(node, {2500000, 3500000, 1500000, finish}, true);
  const auto log = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("window=5.250s frames=2 failed=1 partial=false"), std::string::npos);
  EXPECT_NE(
    log.find("pre=2.000ms infer=3.000ms post=1.000ms process=6.000ms fps=0.381"),
    std::string::npos);
  YoloPerfTestAccess::expect_counts(node, 0, 0);
  EXPECT_EQ(YoloPerfTestAccess::started(node), finish);
}

TEST_F(YoloPerfTest, TracksComputationAndCallbackSeparatelyWithWindowMaximum)
{
  YoloDetectorNode node;
  const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(1));
  YoloPerfTestAccess::start(node, start);
  YoloPerfTestAccess::record(
    node, {1000000, 2000000, 3000000, start + std::chrono::seconds(1), 4000000, 12000000},
    true);
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::record(
    node, {1000000, 2000000, 3000000, start + std::chrono::seconds(5), 0, 8000000}, true);
  const auto log = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("process=6.000ms fps=0.400"), std::string::npos);
  EXPECT_NE(log.find("track=2.000ms total=8.000ms total_max=10.000ms"), std::string::npos);
  EXPECT_NE(log.find("callback=10.000ms callback_max=12.000ms"), std::string::npos);
}

TEST_F(YoloPerfTest, ContinuousFailureStillReportsWithoutDivisionByZero)
{
  YoloDetectorNode node;
  const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(1));
  YoloPerfTestAccess::start(node, start);
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::record(node, {0, 0, 0, start + std::chrono::milliseconds(5500)}, false);
  const auto log = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("window=5.500s frames=0 failed=1 partial=false"), std::string::npos);
  EXPECT_NE(log.find("pre=N/A infer=N/A post=N/A process=N/A fps=0.000"), std::string::npos);
  YoloPerfTestAccess::expect_counts(node, 0, 0);
}

TEST_F(YoloPerfTest, SourceAgeUsesValidSuccessSamplesAndKeepsSeparateMaxima)
{
  YoloDetectorNode node;
  const auto start=std::chrono::steady_clock::time_point(std::chrono::seconds(1));
  YoloPerfTestAccess::start(node,start);
  YoloPerfTestAccess::record(node,{0,0,0,start+std::chrono::seconds(1),0,0,200000000,300000000},true);
  YoloPerfTestAccess::record(node,{0,0,0,start+std::chrono::seconds(2),0,0,900000000,900000000},false);
  YoloPerfTestAccess::record(node,{0,0,0,start+std::chrono::seconds(3)},true); // No usable source stamp.
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::record(node,{0,0,0,start+std::chrono::seconds(5),0,0,400000000,500000000},true);
  const auto log=::testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("age_samples=2 input_age=300.000ms input_age_max=400.000ms output_age=400.000ms output_age_max=500.000ms"),std::string::npos);
}

TEST_F(YoloPerfTest, DisableFlushesPartialWindowOnlyOnce)
{
  YoloDetectorNode node;
  const auto start = std::chrono::steady_clock::now() - std::chrono::seconds(1);
  YoloPerfTestAccess::start(node, start);
  YoloPerfTestAccess::arm(node);
  YoloPerfTestAccess::record(node, {1000000, 2000000, 3000000, start}, true);
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::disable(node);
  const auto log = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("frames=1 failed=0 partial=true"), std::string::npos);
  EXPECT_EQ(log.find("result:"), std::string::npos);
  YoloPerfTestAccess::expect_counts(node, 0, 0);
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::disable(node);
  EXPECT_TRUE(::testing::internal::GetCapturedStderr().empty());
}

TEST_F(YoloPerfTest, CurrentFrameListsAllObjectsAndEscapesClassText)
{
  YoloDetectorNode node;
  const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(1));
  YoloPerfTestAccess::start(node, start);
  vision_msgs::msg::Detection2DArray current;
  current.header.stamp.sec = 17; current.header.stamp.nanosec = 42;
  vision_msgs::msg::Detection2D detection;
  vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
  hypothesis.hypothesis.class_id = "red\n\"box";
  hypothesis.hypothesis.score = 0.95;
  detection.results.push_back(hypothesis);
  detection.bbox.center.position.x = 100; detection.bbox.center.position.y = 80;
  detection.bbox.size_x = 20; detection.bbox.size_y = 40;
  current.detections = {detection, detection};
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::report(node, {1, 2, 3, start + std::chrono::seconds(5)}, current);
  const auto log = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("stamp=17.000000042 objects=2"), std::string::npos);
  EXPECT_NE(log.find("#0 class=\"red\\n\\\"box\" score=0.950 box_px=(90.0,60.0,20.0,40.0)"),
    std::string::npos);
  EXPECT_NE(log.find("#1 class="), std::string::npos);
  // The next window must describe its empty current frame, not the prior detections.
  current.detections.clear();
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::report(node, {1, 2, 3, start + std::chrono::seconds(10)}, current);
  const auto empty = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(empty.find("objects=0 none"), std::string::npos);
  EXPECT_EQ(empty.find("red"), std::string::npos);
}

TEST_F(YoloPerfTest, FailureSampleIsNotAnEmptySuccessfulDetection)
{
  YoloDetectorNode node;
  const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(1));
  YoloPerfTestAccess::start(node, start);
  vision_msgs::msg::Detection2DArray current;
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::report(node, {0, 0, 0, start + std::chrono::seconds(5)}, current, "Run failed\n");
  const auto log = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("error=\"Run failed\\n\""), std::string::npos);
  EXPECT_EQ(log.find("objects=0 none"), std::string::npos);
}

TEST_F(YoloPerfTest, SuppressedInfoStillResetsTheWindow)
{
  YoloDetectorNode node;
  const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(1));
  YoloPerfTestAccess::start(node, start);
  node.get_logger().set_level(rclcpp::Logger::Level::Warn);
  ::testing::internal::CaptureStderr();
  YoloPerfTestAccess::record(node, {1, 2, 3, start + std::chrono::seconds(6)}, true);
  const auto log = ::testing::internal::GetCapturedStderr();
  node.get_logger().set_level(rclcpp::Logger::Level::Info);
  EXPECT_TRUE(log.empty());
  YoloPerfTestAccess::expect_counts(node, 0, 0);
  EXPECT_EQ(YoloPerfTestAccess::started(node), start + std::chrono::seconds(6));
}

}  // namespace k1muse_perception
