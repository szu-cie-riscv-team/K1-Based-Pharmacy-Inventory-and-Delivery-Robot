#pragma once

#include "k1muse_perception/depth_geometry.hpp"

#include <nlohmann/json.hpp>

namespace k1muse_perception
{
nlohmann::json sample_restock(
  const DepthImageView &, const sensor_msgs::msg::CameraInfo &, const nlohmann::json &);
}
