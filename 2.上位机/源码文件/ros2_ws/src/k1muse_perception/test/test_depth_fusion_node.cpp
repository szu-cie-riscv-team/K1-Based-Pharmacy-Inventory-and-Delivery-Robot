#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>

#include "depth_test_data.hpp"
#include "k1muse_perception/depth_fusion_node.hpp"

using namespace std::chrono_literals;
using Transition = lifecycle_msgs::msg::Transition;
using State = lifecycle_msgs::msg::State;

class DepthNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    static int sequence = 0;
    const auto prefix = "/c10_test_" + std::to_string(++sequence);
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("detections_topic", prefix + "/detections"),
        rclcpp::Parameter("depth_topic", prefix + "/depth"),
        rclcpp::Parameter("camera_info_topic", prefix + "/info"),
        rclcpp::Parameter("output_topic", prefix + "/output")});
    node = std::make_shared<k1muse_perception::DepthFusionNode>(options);
    peer = std::make_shared<rclcpp::Node>("depth_test_peer_" + std::to_string(sequence));
    det_pub = peer->create_publisher<vision_msgs::msg::Detection2DArray>(prefix + "/detections", 1);
    depth_pub = peer->create_publisher<sensor_msgs::msg::Image>(
      prefix + "/depth",
      rclcpp::SensorDataQoS().keep_last(1));
    info_pub = peer->create_publisher<sensor_msgs::msg::CameraInfo>(
      prefix + "/info",
      rclcpp::SensorDataQoS().keep_last(1));
    subscription = peer->create_subscription<vision_msgs::msg::Detection3DArray>(
      prefix + "/output", 10,
      [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr message) {
        outputs.push_back(*message);
      });
    executor.add_node(peer);
    executor.add_node(node->get_node_base_interface());
    ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
    ASSERT_TRUE(
      wait_for(
        [this] {
          return det_pub->get_subscription_count() && depth_pub->get_subscription_count() &&
          info_pub->get_subscription_count() && subscription->get_publisher_count();
        }));
    send_info(depth_test::info());
  }

  void TearDown() override
  {
    executor.remove_node(node->get_node_base_interface());
    executor.remove_node(peer);
    node.reset();
    peer.reset();
  }

  template<typename Predicate>
  bool wait_for(Predicate predicate)
  {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      if (predicate()) {return true;}
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  void pump()
  {
    const auto deadline = std::chrono::steady_clock::now() + 30ms;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  void send_info(const sensor_msgs::msg::CameraInfo & message) {info_pub->publish(message); pump();}
  void send_depth(sensor_msgs::msg::Image message, int64_t ns = 100000000000LL)
  {
    message.header = depth_test::header(ns);
    depth_pub->publish(message);
    pump();
  }
  void send_detections(const vision_msgs::msg::Detection2DArray & message)
  {
    det_pub->publish(message);
    pump();
  }
  void pair(int64_t ns = 100000000000LL, double z = 1.0)
  {
    send_detections(depth_test::detections(ns));
    send_depth(depth_test::image(9, 7, z), ns);
  }
  void reconfigure(const std::vector<rclcpp::Parameter> & parameters)
  {
    ASSERT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
    for (const auto & parameter : parameters) {
      ASSERT_TRUE(node->set_parameter(parameter).successful);
    }
    ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
    ASSERT_TRUE(wait_for([this] {return info_pub->get_subscription_count() != 0;}));
    send_info(depth_test::info());
  }

  std::shared_ptr<k1muse_perception::DepthFusionNode> node;
  rclcpp::Node::SharedPtr peer;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr det_pub;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr subscription;
  std::vector<vision_msgs::msg::Detection3DArray> outputs;
};

TEST_F(DepthNodeTest, AlgorithmsPreserveOptionalIdsHypothesesAndOrder)
{
  for (const std::string algorithm : {"roi_median", "center_mean", "yolo_weighted"}) {
    reconfigure({rclcpp::Parameter("algorithm", algorithm)});
    outputs.clear();
    auto detections = depth_test::detections();
    detections.detections.push_back(depth_test::detection(-20, -20, 2, 2, "failed"));
    detections.detections.push_back(depth_test::detection(5, 3, 4, 4, "12"));
    send_detections(detections);
    send_depth(depth_test::image());
    ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
    ASSERT_EQ(outputs[0].detections.size(), 2U);
    EXPECT_EQ(outputs[0].header, detections.header);
    EXPECT_EQ(outputs[0].detections[0].id, "");
    EXPECT_EQ(outputs[0].detections[1].id, "12");
    for (const auto & result : outputs[0].detections) {
      EXPECT_EQ(result.header, detections.header);
      EXPECT_EQ(result.results[0].hypothesis, detections.detections[0].results[0].hypothesis);
      EXPECT_NEAR(result.results[0].pose.pose.position.z, 1.0, 1e-12);
      EXPECT_EQ(result.bbox.center.position, result.results[0].pose.pose.position);
      EXPECT_EQ(result.bbox.center.orientation.w, 1.0);
      EXPECT_EQ(result.bbox.size.x, 0.0);
      EXPECT_EQ(result.results[0].pose.covariance[0], 0.0);
    }
  }
}

TEST_F(DepthNodeTest, EmptyResultsAndInvalidSamplesNeverRepeatOldPosition)
{
  pair();
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
  auto detections = depth_test::detections(100100000000LL);
  detections.detections.clear();
  send_detections(detections);
  send_depth(depth_test::image(), 100100000000LL);
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 2;}));
  EXPECT_TRUE(outputs.back().detections.empty());
  pair(100200000000LL, 0.0);
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 3;}));
  EXPECT_TRUE(outputs.back().detections.empty());
}

TEST_F(DepthNodeTest, DelayedDetectionUsesSourceDepthInsteadOfNewestFrame)
{
  send_depth(depth_test::image(9, 7, 0.8));
  send_depth(depth_test::image(9, 7, 1.2), 100033333333LL);
  send_depth(depth_test::image(9, 7, 1.8), 100066666666LL);
  send_detections(depth_test::detections());
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
  ASSERT_EQ(outputs.back().detections.size(), 1U);
  EXPECT_NEAR(outputs.back().detections[0].bbox.center.position.z, 0.8, 1e-12);
  EXPECT_EQ(outputs.back().header.stamp, depth_test::header().stamp);
}

TEST_F(DepthNodeTest, NearestDepthBracketsRequestWithoutFixedTolerance)
{
  send_depth(depth_test::image(9, 7, 0.8));
  send_detections(depth_test::detections(100040000000LL));
  EXPECT_TRUE(outputs.empty());
  send_depth(depth_test::image(9, 7, 1.2), 100100000000LL);
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
  ASSERT_EQ(outputs[0].detections.size(), 1U);
  EXPECT_EQ(outputs[0].header.stamp, depth_test::header(100040000000LL).stamp);
  EXPECT_NEAR(outputs[0].detections[0].bbox.center.position.z, 0.8, 1e-12);

  send_detections(depth_test::detections(100060000000LL));
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 2;}));
  ASSERT_EQ(outputs[1].detections.size(), 1U);
  EXPECT_NEAR(outputs[1].detections[0].bbox.center.position.z, 1.2, 1e-12);
}

TEST_F(DepthNodeTest, DeactivationClearsBufferedDataAndCalibration)
{
  send_detections(depth_test::detections());
  ASSERT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  send_depth(depth_test::image());
  EXPECT_TRUE(outputs.empty());
  ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(wait_for([this] {return info_pub->get_subscription_count() != 0;}));
  send_info(depth_test::info());
  send_depth(depth_test::image());
  EXPECT_TRUE(outputs.empty());
  pair(100100000000LL, 1.3);
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
  EXPECT_NEAR(outputs.back().detections[0].bbox.center.position.z, 1.3, 1e-12);
  ASSERT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(DepthNodeTest, CalibrationChangeClearsOldPairsAndUpdatesProjection)
{
  send_depth(depth_test::image());
  auto info = depth_test::info();
  info.k[0] = 200;
  send_info(info);
  send_detections(depth_test::detections());
  EXPECT_TRUE(outputs.empty());
  auto detections = depth_test::detections(100100000000LL);
  detections.detections[0].bbox.center.position.x = 6;
  send_detections(detections);
  send_depth(depth_test::image(), 100100000000LL);
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
  EXPECT_DOUBLE_EQ(outputs[0].detections[0].bbox.center.position.x, 0.01);
}

TEST_F(DepthNodeTest, RegressingClockAndQueueOverflowDiscardOldFrames)
{
  send_depth(depth_test::image(9, 7, 1.8));
  send_depth(depth_test::image(9, 7, 0.8), 99000000000LL);
  send_detections(depth_test::detections());
  EXPECT_TRUE(outputs.empty());
  // Detection regression clears the first 99 s frame; deliver a fresh partner.
  send_detections(depth_test::detections(99000000000LL));
  send_depth(depth_test::image(9, 7, 0.8), 99000000000LL);
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
  EXPECT_NEAR(outputs.back().detections[0].bbox.center.position.z, 0.8, 1e-12);
  reconfigure({rclcpp::Parameter("sync_queue_size", 2)});
  outputs.clear();
  send_depth(depth_test::image(9, 7, 0.8));
  send_depth(depth_test::image(9, 7, 1.2), 100050000000LL);
  send_depth(depth_test::image(9, 7, 1.5), 100100000000LL);
  send_detections(depth_test::detections());
  ASSERT_TRUE(wait_for([this] {return outputs.size() == 1;}));
  ASSERT_EQ(outputs[0].detections.size(), 1U);
  EXPECT_NEAR(outputs[0].detections[0].bbox.center.position.z, 1.2, 1e-12);
}

TEST_F(DepthNodeTest, InvalidImageFrameOrCalibrationProducesNoPose)
{
  auto detections = depth_test::detections();
  detections.header.frame_id = "depth_optical_frame";
  detections.detections[0].header = detections.header;
  send_detections(detections);
  send_depth(depth_test::image());
  EXPECT_TRUE(outputs.empty());
  auto info = depth_test::info();
  info.k[0] = 0;
  send_info(info);
  pair(100100000000LL);
  EXPECT_TRUE(outputs.empty());
  send_info(depth_test::info());
  send_detections(depth_test::detections(100200000000LL));
  auto image = depth_test::image();
  image.encoding = "rgb8";
  send_depth(image, 100200000000LL);
  send_detections(depth_test::detections(100300000000LL));
  send_depth(image, 100300000000LL);
  EXPECT_TRUE(outputs.empty());
  send_depth(depth_test::image(8, 7), 100400000000LL);
  send_detections(depth_test::detections(100500000000LL));
  send_depth(depth_test::image(8, 7), 100500000000LL);
  EXPECT_TRUE(outputs.empty());
}

TEST_F(DepthNodeTest, RejectsInvalidStartupParameters)
{
  const std::vector<rclcpp::Parameter> invalid = {
    rclcpp::Parameter("algorithm", "unknown"), rclcpp::Parameter("center_window_size", 4),
    rclcpp::Parameter("min_valid_count", 0), rclcpp::Parameter("sync_queue_size", 0),
    rclcpp::Parameter("max_depth_m", 0.1),
    rclcpp::Parameter("output_topic", "")};
  for (const auto & parameter : invalid) {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__node:=depth_invalid_config"});
    options.parameter_overrides({parameter});
    auto invalid_node = std::make_shared<k1muse_perception::DepthFusionNode>(options);
    EXPECT_EQ(
      invalid_node->configure().id(),
      State::PRIMARY_STATE_UNCONFIGURED) << parameter.get_name();
  }
}

TEST_F(DepthNodeTest, QrUsesSourceDepthIndependentlyAndCancelDoesNotReplay)
{
  auto qr = peer->create_publisher<vision_msgs::msg::Detection2DArray>(
    "/k1muse/perception/qr_depth/requests", 1);
  std::vector<vision_msgs::msg::Detection3DArray> points;
  auto out = peer->create_subscription<vision_msgs::msg::Detection3DArray>(
    "/k1muse/perception/qr_depth/points", 1,
    [&](vision_msgs::msg::Detection3DArray::ConstSharedPtr m){points.push_back(*m);});
  ASSERT_TRUE(wait_for([&]{return qr->get_subscription_count() && out->get_publisher_count();}));
  send_depth(depth_test::image(9,7,.3));
  auto request = depth_test::detections(100045000000LL); request.detections.resize(1);
  request.detections[0].id="A/1/left";qr->publish(request);pump();
  EXPECT_TRUE(points.empty());
  send_depth(depth_test::image(9,7,.6),100100000000LL);
  ASSERT_TRUE(wait_for([&]{return points.size()==1;}));
  ASSERT_EQ(points[0].detections.size(),1u);
  EXPECT_EQ(points[0].header,request.header);EXPECT_EQ(points[0].detections[0].id,"A/1/left");
  EXPECT_NEAR(points[0].detections[0].bbox.center.position.z,.3,1e-6);
  EXPECT_TRUE(outputs.empty()); // Never inject QR into the YOLO output stream.
  request.header=depth_test::header(101000000000LL);request.detections[0].header=request.header;
  qr->publish(request);pump(); // No matching depth yet.
  qr->publish(vision_msgs::msg::Detection2DArray{});pump();
  send_depth(depth_test::image(9,7,.6),101000000000LL);EXPECT_EQ(points.size(),1u);
  request.header=depth_test::header(102000000000LL);request.detections[0].header=request.header;
  qr->publish(request);pump();send_depth(depth_test::image(9,7,0),102000000000LL);
  ASSERT_TRUE(wait_for([&]{return points.size()==2;}));EXPECT_TRUE(points.back().detections.empty());
}

TEST_F(DepthNodeTest, ModesStopImageInputAndExcludeYoloForSurvey)
{
  auto camera=std::make_shared<rclcpp::Node>("front_camera","/k1muse");
  camera->declare_parameter<bool>("align_depth.enable",true);
  executor.add_node(camera);
  using Control=k1muse_interfaces::srv::WebRequest;
  auto control=peer->create_client<Control>("/k1muse/perception/depth/control");
  ASSERT_TRUE(wait_for([&]{return control->service_is_ready();}));
  auto mode=[&](const std::string &value) {
      auto request=std::make_shared<Control::Request>();request->operation="set_mode";
      request->arguments="{\"mode\":\""+value+"\"}";
      auto result=control->async_send_request(request);
      EXPECT_TRUE(wait_for([&]{return result.wait_for(0s)==std::future_status::ready;}));
      return result.get()->accepted;
    };
  ASSERT_TRUE(mode("off"));
  ASSERT_TRUE(wait_for([&]{return !depth_pub->get_subscription_count() && !det_pub->get_subscription_count();}));
  EXPECT_FALSE(camera->get_parameter("align_depth.enable").as_bool());
  ASSERT_TRUE(mode("marker"));
  ASSERT_TRUE(wait_for([&]{return depth_pub->get_subscription_count() && !det_pub->get_subscription_count();}));
  EXPECT_TRUE(camera->get_parameter("align_depth.enable").as_bool());
  ASSERT_TRUE(mode("both"));
  ASSERT_TRUE(wait_for([&]{return det_pub->get_subscription_count()>0;}));
  EXPECT_FALSE(mode("invalid"));
  ASSERT_TRUE(mode("off"));
  executor.remove_node(camera);
}
