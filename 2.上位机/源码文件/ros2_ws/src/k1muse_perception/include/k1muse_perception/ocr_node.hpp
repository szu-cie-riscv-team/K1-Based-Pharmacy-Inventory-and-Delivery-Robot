#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <k1muse_interfaces/srv/web_request.hpp>
#include <nlohmann/json.hpp>
#include "k1muse_perception/ocr_engine.hpp"

namespace k1muse_perception
{
// Optional diagnostic sidecar. No camera subscription or business inference permit.
class OcrNode : public rclcpp::Node
{
public:
  explicit OcrNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~OcrNode() override;
  void try_submit(sensor_msgs::msg::Image::ConstSharedPtr image,
    const vision_msgs::msg::Detection2DArray & detections) noexcept;
  void shutdown();

private:
  using Json = nlohmann::json;
  using Control = k1muse_interfaces::srv::WebRequest;
  struct Box {std::string id; cv::Rect roi;};
  struct Item
  {
    Json context;
    sensor_msgs::msg::Image::ConstSharedPtr image;
    cv::Rect roi;
  };
  void control(const Control::Request & request, Control::Response & response);
  void capture(Item & item); // mutex held; references only, no image processing.
  void worker_loop();
  void process_frame(OcrEngine & engine, const Item & item);
  void publish(const Item & item, const std::string & status,
    const std::string & error = "", Json details = Json::object());

  OcrConfig config_;
  bool enable_perf_stats_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Service<Control>::SharedPtr service_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<Item> pending_;
  std::map<std::string, std::set<std::string>> seen_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_image_;
  std::vector<Box> latest_boxes_;
  bool enabled_{true}, quitting_{false};
  std::string model_error_;
  std::atomic_bool stop_{false}; // Application teardown only, never a task/stage stop.
  std::thread worker_;
};
}  // namespace k1muse_perception
