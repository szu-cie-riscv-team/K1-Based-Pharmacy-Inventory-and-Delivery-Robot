#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "depth_test_data.hpp"
#include "k1muse_perception/depth_fusion_node.hpp"
#include "k1muse_perception/target_transform_node.hpp"

using namespace std::chrono_literals;
using Array = vision_msgs::msg::Detection3DArray;
using Transform = geometry_msgs::msg::TransformStamped;

namespace
{

Transform edge(
  const std::string & parent, const std::string & child,
  double x = 0, double y = 0, double z = 0,
  double roll = 0, double pitch = 0, double yaw = 0, int sec = 100)
{
  Transform t;
  t.header.frame_id = parent;
  t.header.stamp.sec = sec;
  t.child_frame_id = child;
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = z;
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  t.transform.rotation = tf2::toMsg(q);
  return t;
}

Array targets(const std::string & frame = "optical", const std::string & id = "", int sec = 100)
{
  Array a;
  a.header.frame_id = frame;
  a.header.stamp.sec = sec;
  vision_msgs::msg::Detection3D d;
  d.header = a.header;
  d.id = id;
  d.bbox.center.position.x = 0.2;
  d.bbox.center.position.y = 0.3;
  d.bbox.center.position.z = 1.0;
  d.bbox.center.orientation.w = 1;
  vision_msgs::msg::ObjectHypothesisWithPose h;
  h.hypothesis.class_id = "box";
  h.hypothesis.score = 0.85;
  h.pose.pose = d.bbox.center;
  a.detections.push_back(d);
  a.detections.back().results.push_back(h);
  return a;
}

template<typename Point>
void expect_point(const Point & p, double x, double y, double z)
{
  EXPECT_NEAR(p.x, x, 1e-9);
  EXPECT_NEAR(p.y, y, 1e-9);
  EXPECT_NEAR(p.z, z, 1e-9);
}

}  // namespace

TEST(TargetTransformGeometry, OpticalBasisInverseAndArchivedMountDirection)
{
  tf2::BufferCore buffer;
  const double pi = std::acos(-1);
  ASSERT_TRUE(buffer.setTransform(edge("stage", "camera", 0.140406), "test", true));
  ASSERT_TRUE(buffer.setTransform(edge("stage", "arm", 0.030406), "test", true));
  ASSERT_TRUE(
    buffer.setTransform(
      edge("camera", "optical", 0, 0, 0, -pi / 2, 0, -pi / 2), "test",
      true));
  const auto time = tf2::TimePoint(std::chrono::seconds(100));
  const auto transform = buffer.lookupTransform("arm", "optical", time);
  const auto input = targets();
  Array output;
  ASSERT_TRUE(k1muse_perception::transform_targets(input, transform, output));
  ASSERT_EQ(output.detections.size(), 1u);
  expect_point(output.detections[0].bbox.center.position, 1.11, -0.2, -0.3);
  tf2::Transform optical_to_camera;
  tf2::fromMsg(buffer.lookupTransform("camera", "optical", time).transform, optical_to_camera);
  // The three optical basis vectors map to -Y, -Z and +X: a proper rotation.
  EXPECT_NEAR(optical_to_camera.getBasis().determinant(), 1.0, 1e-12);
  const auto optical_x = optical_to_camera.getBasis() * tf2::Vector3(1, 0, 0);
  EXPECT_NEAR(optical_x.y(), -1, 1e-12);
  const auto optical_y = optical_to_camera.getBasis() * tf2::Vector3(0, 1, 0);
  EXPECT_NEAR(optical_y.z(), -1, 1e-12);
  const auto optical_z = optical_to_camera.getBasis() * tf2::Vector3(0, 0, 1);
  EXPECT_NEAR(optical_z.x(), 1, 1e-12);
  auto reverse_input = output;
  Array reversed;
  ASSERT_TRUE(
    k1muse_perception::transform_targets(
      reverse_input, buffer.lookupTransform("optical", "arm", time), reversed));
  expect_point(reversed.detections[0].bbox.center.position, 0.2, 0.3, 1);
  EXPECT_EQ(input, targets());
}

TEST(TargetTransformGeometry, PreservesMetadataWithoutInventingOrientationOrDimensions)
{
  auto input = targets("optical", "track-7");
  input.detections.push_back(targets().detections[0]);
  auto & hypothesis = input.detections[0].results[0];
  auto alternate = hypothesis;
  alternate.hypothesis.class_id = "bottle";
  alternate.hypothesis.score = 0.2;
  input.detections[0].results.push_back(alternate);
  const auto before = input;
  Array output;
  ASSERT_TRUE(
    k1muse_perception::transform_targets(
      input, edge("stage", "optical", 1, 2, 3, 0, 0, std::acos(-1) / 2), output));
  ASSERT_EQ(output.detections.size(), 2u);
  EXPECT_EQ(output.header.stamp, input.header.stamp);
  EXPECT_EQ(output.header.frame_id, "stage");
  EXPECT_EQ(output.detections[0].header, output.header);
  EXPECT_EQ(output.detections[0].id, "track-7");
  EXPECT_TRUE(output.detections[1].id.empty());
  for (size_t i = 0; i < 2; ++i) {
    const auto & h = output.detections[0].results[i];
    EXPECT_EQ(h.hypothesis, input.detections[0].results[i].hypothesis);
    expect_point(h.pose.pose.position, 0.7, 2.2, 4);
    EXPECT_DOUBLE_EQ(h.pose.pose.orientation.w, 1);
    EXPECT_DOUBLE_EQ(h.pose.pose.orientation.z, 0);
    for (double value : h.pose.covariance) {
      EXPECT_DOUBLE_EQ(value, 0);
    }
  }
  expect_point(output.detections[0].bbox.size, 0, 0, 0);
  EXPECT_EQ(input, before);
}

TEST(TargetTransformGeometry, RejectsInvalidHeadersAndSkipsBadTargetsWithoutStaleOutput)
{
  auto input = targets();
  auto invalid = input.detections[0];
  invalid.results[0].pose.pose.position.z = std::numeric_limits<double>::quiet_NaN();
  input.detections.push_back(invalid);
  invalid = input.detections[0];
  invalid.header.frame_id = "wrong";
  input.detections.push_back(invalid);
  invalid = input.detections[0];
  invalid.results.clear();
  input.detections.push_back(invalid);
  invalid = input.detections[0];
  invalid.bbox.center.position.x = std::numeric_limits<double>::infinity();
  input.detections.push_back(invalid);
  Array output;
  auto transform = edge("stage", "optical");
  ASSERT_TRUE(k1muse_perception::transform_targets(input, transform, output));
  EXPECT_EQ(output.detections.size(), 1u);
  input.detections.erase(input.detections.begin());
  ASSERT_TRUE(k1muse_perception::transform_targets(input, transform, output));
  EXPECT_TRUE(output.detections.empty());
  input.detections.clear();
  ASSERT_TRUE(k1muse_perception::transform_targets(input, transform, output));
  EXPECT_TRUE(output.detections.empty());
  input.header.stamp.sec = 0;
  EXPECT_FALSE(k1muse_perception::transform_targets(input, transform, output));
  input = targets();
  transform.child_frame_id = "wrong";
  EXPECT_FALSE(k1muse_perception::transform_targets(input, transform, output));
  transform = edge("stage", "optical");
  transform.transform.rotation.w = 0;
  EXPECT_FALSE(k1muse_perception::transform_targets(input, transform, output));
}

class TargetNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    static int sequence = 0;
    prefix = "c11_" + std::to_string(++sequence);
    peer = std::make_shared<rclcpp::Node>(prefix + "_peer");
    observer = std::make_unique<tf2_ros::Buffer>(peer->get_clock());
    observer_listener = std::make_unique<tf2_ros::TransformListener>(*observer, peer, false);
    static_tf = std::make_unique<tf2_ros::StaticTransformBroadcaster>(peer);
    dynamic_tf = std::make_unique<tf2_ros::TransformBroadcaster>(peer);
    publisher = peer->create_publisher<Array>("/" + prefix + "/input", 1);
    subscription = peer->create_subscription<Array>(
      "/" + prefix + "/output", 10,
      [this](Array::ConstSharedPtr message) {outputs.push_back(*message);});
    executor.add_node(peer);
  }

  void TearDown() override
  {
    if (node) {executor.remove_node(node);}
    executor.remove_node(peer);
  }

  void start(std::vector<rclcpp::Parameter> overrides = {})
  {
    std::vector<rclcpp::Parameter> parameters{
      {"input_topic", "/" + prefix + "/input"}, {"output_topic", "/" + prefix + "/output"},
      {"stage_frame", prefix + "_stage"}, {"camera_link_frame", prefix + "_camera"},
      {"target_frame", prefix + "_arm"}};
    parameters.insert(parameters.end(), overrides.begin(), overrides.end());
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__node:=" + prefix + "_transform"});
    options.parameter_overrides(parameters);
    node = std::make_shared<k1muse_perception::TargetTransformNode>(options);
    executor.add_node(node);
    ASSERT_TRUE(
      wait_for(
        [this] {
          return publisher->get_subscription_count() && subscription->get_publisher_count();
        }));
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
    const auto deadline = std::chrono::steady_clock::now() + 40ms;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  Transform optical_edge()
  {
    const double pi = std::acos(-1);
    return edge(prefix + "_camera", prefix + "_optical", 0, 0, 0, -pi / 2, 0, -pi / 2);
  }

  void wait_tf(int sec = 100)
  {
    ASSERT_TRUE(
      wait_for(
        [this, sec] {
          return observer->canTransform(
            prefix + "_arm", prefix + "_optical",
            tf2::TimePoint(std::chrono::seconds(sec)));
        }));
    pump();
  }

  std::string prefix;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<rclcpp::Node> peer;
  std::unique_ptr<tf2_ros::Buffer> observer;
  std::unique_ptr<tf2_ros::TransformListener> observer_listener;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf;
  std::unique_ptr<tf2_ros::TransformBroadcaster> dynamic_tf;
  std::shared_ptr<k1muse_perception::TargetTransformNode> node;
  rclcpp::Publisher<Array>::SharedPtr publisher;
  rclcpp::Subscription<Array>::SharedPtr subscription;
  std::vector<Array> outputs;
};

TEST_F(TargetNodeTest, CameraMountRotationUsesArmReferenceWithZeroArmHeight)
{
  const double half_pi = std::acos(-1) / 2;
  start({{"camera_mount_rpy", std::vector<double>{0, 0, half_pi}}});
  static_tf->sendTransform(optical_edge());
  wait_tf();
  publisher->publish(targets(prefix + "_optical", "track-3"));
  ASSERT_TRUE(wait_for([this] {return !outputs.empty();}));
  ASSERT_EQ(outputs.back().detections.size(), 1u);
  // Camera yaw -> stage: (.340406,1,-.3); arm origin is .030406 forward at Z=0.
  expect_point(outputs.back().detections[0].bbox.center.position, 0.31, 1, -0.3);
  EXPECT_EQ(outputs.back().detections[0].id, "track-3");
  EXPECT_EQ(outputs.back().header.frame_id, prefix + "_arm");
  EXPECT_TRUE(node->has_parameter("arm_mount_xyz"));
  EXPECT_FALSE(node->has_parameter("mechanical_arm_mount_xyz"));
  EXPECT_FALSE(
    node->set_parameter(
      rclcpp::Parameter("camera_mount_xyz", std::vector<double>{1, 2, 3})).successful);
}

TEST_F(TargetNodeTest, ExternalOwnershipLateTfAndNoReplayOfMissingObservation)
{
  start({{"publish_mount_tf", false}});
  static_tf->sendTransform(optical_edge());
  pump();
  EXPECT_FALSE(observer->canTransform(prefix + "_arm", prefix + "_optical", tf2::TimePointZero));
  publisher->publish(targets(prefix + "_optical", "missed"));
  pump();
  EXPECT_TRUE(outputs.empty());
  static_tf->sendTransform(
    std::vector<Transform>{
    edge(prefix + "_stage", prefix + "_camera", 0.140406),
    edge(prefix + "_stage", prefix + "_arm", 0.030406), optical_edge()});
  wait_tf();
  EXPECT_TRUE(outputs.empty());
  publisher->publish(targets(prefix + "_optical", ""));
  ASSERT_TRUE(wait_for([this] {return !outputs.empty();}));
  EXPECT_TRUE(outputs.back().detections[0].id.empty());
  expect_point(outputs.back().detections[0].bbox.center.position, 1.11, -0.2, -0.3);
  auto empty = targets(prefix + "_optical");
  empty.detections.clear();
  const auto count = outputs.size();
  publisher->publish(empty);
  ASSERT_TRUE(wait_for([this, count] {return outputs.size() > count;}));
  EXPECT_TRUE(outputs.back().detections.empty());
}

TEST_F(TargetNodeTest, UsesObservationTimeRejectsFutureAndZeroInsteadOfLatestTf)
{
  start({{"publish_mount_tf", false}});
  static_tf->sendTransform(std::vector<Transform>{
    edge(prefix + "_stage", prefix + "_arm", 0.030406), optical_edge()});
  dynamic_tf->sendTransform(edge(prefix + "_stage", prefix + "_camera", 0.140406));
  pump();
  dynamic_tf->sendTransform(edge(prefix + "_stage", prefix + "_camera", 10.140406, 0, 0, 0, 0, 0, 101));
  wait_tf();
  publisher->publish(targets(prefix + "_optical", "old", 100));
  ASSERT_TRUE(wait_for([this] {return !outputs.empty();}));
  expect_point(outputs.back().detections[0].bbox.center.position, 1.11, -0.2, -0.3);
  const auto count = outputs.size();
  publisher->publish(targets(prefix + "_optical", "future", 102));
  pump();
  publisher->publish(targets(prefix + "_optical", "zero", 0));
  pump();
  EXPECT_EQ(outputs.size(), count);
}

TEST_F(TargetNodeTest, ActualC10DepthOutputFlowsToArmWithOnlyXSubtraction)
{
  start();
  static_tf->sendTransform(optical_edge());
  wait_tf();
  rclcpp::NodeOptions options;
  options.parameter_overrides(
  {
    {"detections_topic", "/" + prefix + "/detections"},
    {"depth_topic", "/" + prefix + "/depth"}, {"camera_info_topic", "/" + prefix + "/info"},
    {"output_topic", "/" + prefix + "/input"}});
  auto depth = std::make_shared<k1muse_perception::DepthFusionNode>(options);
  executor.add_node(depth->get_node_base_interface());
  ASSERT_EQ(depth->configure().id(), 2u);
  ASSERT_EQ(depth->activate().id(), 3u);
  auto detections_pub = peer->create_publisher<vision_msgs::msg::Detection2DArray>(
    "/" + prefix + "/detections", 1);
  auto depth_pub = peer->create_publisher<sensor_msgs::msg::Image>(
    "/" + prefix + "/depth",
    rclcpp::SensorDataQoS());
  auto info_pub = peer->create_publisher<sensor_msgs::msg::CameraInfo>(
    "/" + prefix + "/info",
    rclcpp::SensorDataQoS());
  ASSERT_TRUE(
    wait_for(
      [&] {
        return detections_pub->get_subscription_count() && depth_pub->get_subscription_count() &&
        info_pub->get_subscription_count();
      }));
  auto info = depth_test::info();
  info.header.frame_id = prefix + "_optical";
  info_pub->publish(info);
  pump();
  auto image = depth_test::image();
  image.header = info.header;
  auto detections = depth_test::detections();
  detections.header = info.header;
  detections.detections[0].header = info.header;
  detections.detections[0].id = "c09-id";
  depth_pub->publish(image);
  pump();
  detections_pub->publish(detections);
  ASSERT_TRUE(wait_for([this] {return !outputs.empty();}));
  ASSERT_EQ(outputs.back().detections.size(), 1u);
  expect_point(outputs.back().detections[0].bbox.center.position, 1.11, 0, 0);
  EXPECT_EQ(outputs.back().detections[0].id, "c09-id");
  EXPECT_EQ(outputs.back().header.stamp, detections.header.stamp);
  depth->deactivate();
  executor.remove_node(depth->get_node_base_interface());
}

TEST_F(TargetNodeTest, InvalidConfigurationFailsBeforeBroadcastAndTopicRemapsCannotLoop)
{
  for (const auto & overrides : std::vector<std::vector<rclcpp::Parameter>>{
    {{"camera_mount_xyz", std::vector<double>{1, 2}}},
    {{"camera_mount_rpy", std::vector<double>{0, 0, std::numeric_limits<double>::infinity()}}},
    {{"camera_link_frame", std::string("lift_stage_link")}},
    {{"stage_frame", std::string("/stage")}},
    {{"input_topic", std::string("same")}, {"output_topic", std::string("same")}}})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    EXPECT_THROW(
      std::make_shared<k1muse_perception::TargetTransformNode>(
        options), std::invalid_argument);
  }
  rclcpp::NodeOptions options;
  options.arguments(
    {"--ros-args", "-r",
      "/k1muse/perception/arm_targets:=/k1muse/perception/detections_3d"});
  EXPECT_THROW(
    std::make_shared<k1muse_perception::TargetTransformNode>(
      options), std::invalid_argument);
}
