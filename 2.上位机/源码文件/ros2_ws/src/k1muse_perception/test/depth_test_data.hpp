#pragma once

#include <cmath>
#include <cstring>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

namespace depth_test
{

inline std_msgs::msg::Header header(int64_t ns = 100000000000LL)
{
  std_msgs::msg::Header result;
  result.frame_id = "front_camera_color_optical_frame";
  result.stamp.sec = ns / 1000000000;
  result.stamp.nanosec = ns % 1000000000;
  return result;
}

inline void set_depth(sensor_msgs::msg::Image & image, uint32_t u, uint32_t v, double z)
{
  const bool floating = image.encoding == "32FC1";
  const size_t bytes = floating ? 4 : 2;
  uint32_t bits;
  if (floating) {
    const float value = z;
    std::memcpy(&bits, &value, 4);
  } else {
    bits = static_cast<uint16_t>(std::round(z * 1000));
  }
  for (size_t i = 0; i < bytes; ++i) {
    const size_t shift = image.is_bigendian ? bytes - 1 - i : i;
    image.data[v * image.step + u * bytes + i] = (bits >> (shift * 8)) & 255;
  }
}

inline sensor_msgs::msg::Image image(
  uint32_t width = 9, uint32_t height = 7, double z = 1.0,
  bool floating = false, bool big_endian = false)
{
  sensor_msgs::msg::Image result;
  result.header = header();
  result.width = width;
  result.height = height;
  result.encoding = floating ? "32FC1" : "16UC1";
  result.is_bigendian = big_endian;
  result.step = width * (floating ? 4 : 2) + 4;
  result.data.resize(result.step * height, 0xAA);
  for (uint32_t v = 0; v < height; ++v) {
    for (uint32_t u = 0; u < width; ++u) {
      set_depth(result, u, v, z);
    }
  }
  return result;
}

inline sensor_msgs::msg::CameraInfo info(uint32_t width = 9, uint32_t height = 7)
{
  sensor_msgs::msg::CameraInfo result;
  result.header = header();
  result.width = width;
  result.height = height;
  result.k = {100.0, 0.0, 4.0, 0.0, 120.0, 3.0, 0.0, 0.0, 1.0};
  result.distortion_model = "plumb_bob";
  result.d.assign(5, 0.0);
  return result;
}

inline vision_msgs::msg::Detection2D detection(
  double u = 4, double v = 3, double width = 8, double height = 6,
  const std::string & id = "")
{
  vision_msgs::msg::Detection2D result;
  result.header = header();
  result.id = id;
  result.bbox.center.position.x = u;
  result.bbox.center.position.y = v;
  result.bbox.size_x = width;
  result.bbox.size_y = height;
  vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
  hypothesis.hypothesis.class_id = "box";
  hypothesis.hypothesis.score = 0.85;
  result.results.push_back(hypothesis);
  return result;
}

inline vision_msgs::msg::Detection2DArray detections(int64_t ns = 100000000000LL)
{
  vision_msgs::msg::Detection2DArray result;
  result.header = header(ns);
  result.detections.push_back(detection());
  result.detections[0].header = result.header;
  return result;
}

}  // namespace depth_test
