#include "k1muse_perception/ocr_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>
#include <pthread.h>
#include <sched.h>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace k1muse_perception
{
OcrNode::OcrNode(const rclcpp::NodeOptions & options) : Node("ocr_detector", options)
{
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  enable_perf_stats_ = declare_parameter<bool>("enable_perf_stats", false, startup);
  config_.det_model_path = declare_parameter<std::string>("det_model_path", "", startup);
  config_.rec_model_path = declare_parameter<std::string>("rec_model_path", "", startup);
  config_.dictionary_path = declare_parameter<std::string>("dictionary_path", "", startup);
  config_.det_width = declare_parameter<int>("det_width", 640, startup);
  config_.det_height = declare_parameter<int>("det_height", 640, startup);
  config_.rec_width = declare_parameter<int>("rec_width", 320, startup);
  config_.rec_height = declare_parameter<int>("rec_height", 48, startup);
  config_.det_threshold = declare_parameter<double>("det_threshold", 0.3, startup);
  config_.box_threshold = declare_parameter<double>("box_threshold", 0.6, startup);
  config_.unclip_ratio = declare_parameter<double>("unclip_ratio", 2.0, startup);
  config_.nms_threshold = declare_parameter<double>("nms_threshold", 0.5, startup);
  const int candidates = declare_parameter<int>("max_candidates", 256, startup);
  const int lines = declare_parameter<int>("max_text_lines", 32, startup);
  if (candidates <= 0 || lines <= 0) {throw std::invalid_argument("OCR budgets must be positive");}
  config_.max_candidates = static_cast<std::size_t>(candidates);
  config_.max_text_lines = static_cast<std::size_t>(lines);
  config_.rec_output_logits = declare_parameter<bool>("rec_output_logits", false, startup);
  const auto topic = declare_parameter<std::string>(
    "observations_topic", "/k1muse/perception/ocr/observations", startup);
  publisher_ = create_publisher<std_msgs::msg::String>(topic, rclcpp::QoS(10).reliable());
  service_ = create_service<Control>("/k1muse/perception/ocr/control",
    [this](Control::Request::SharedPtr request, Control::Response::SharedPtr response) {
      control(*request, *response);
    });
  worker_ = std::thread(&OcrNode::worker_loop, this);
}

OcrNode::~OcrNode() {shutdown();}

void OcrNode::capture(Item & item)
{
  if (!latest_image_) {return;}
  const auto & stamp = latest_image_->header.stamp;
  if (item.context.contains("after_stamp_ns") &&
    int64_t(stamp.sec)*1000000000LL+stamp.nanosec <= item.context.at("after_stamp_ns").get<int64_t>()) {return;}
  const auto & id = item.context.at("target_id").get_ref<const std::string &>();
  const auto found = std::find_if(latest_boxes_.begin(), latest_boxes_.end(),
    [&](const Box & box) {return box.id == id;});
  if (found != latest_boxes_.end()) {item.image = latest_image_; item.roi = found->roi;}
}

void OcrNode::control(const Control::Request & request, Control::Response & response)
{
  response.operation_id = request.request_id;
  try {
    const auto args = Json::parse(request.arguments.empty() ? "{}" : request.arguments);
    std::vector<Item> notifications;
    std::string error;
    if (request.operation == "observe") {
      const auto task = args.at("task_id").get<std::string>();
      const auto mode = args.at("mode").get<std::string>();
      args.at("shelf_id").get<std::string>(); args.at("layer").get<int>();
      args.at("attempt").get<unsigned>(); args.at("expected_drug").get<std::string>();
      const auto words = args.at("keywords").get<std::vector<std::string>>();
      auto ids = args.at("target_ids").get<std::vector<std::string>>();
      const bool restock = mode=="restock";
      if (task.empty() || (restock ? ids.size()!=1 :
        ((mode != "survey" && mode != "fetch") || words.empty()))) {
        throw std::invalid_argument("invalid_ocr_observation_context");
      }
      if (restock) {args.at("after_stamp_ns").get<int64_t>();}
      for (const auto & id : ids) {
        if (id.empty() || id.find_first_not_of("0123456789") != std::string::npos) {
          throw std::invalid_argument("ocr_requires_tracker_id");
        }
      }
      // Numeric decimal IDs without an integer-width limit (1, 2, 10).
      std::sort(ids.begin(), ids.end(), [](const auto & a, const auto & b) {
        return a.size() != b.size() ? a.size() < b.size() : a < b;
      });
      std::lock_guard<std::mutex> lock(mutex_);
      if (!enabled_ || quitting_) {throw std::runtime_error("ocr_disabled");}
      error = model_error_;
      for (const auto & id : ids) {
        auto context = args; context.erase("target_ids"); context["target_id"] = id;
        const auto key = Json::array({task, args.at("shelf_id"), args.at("layer"),
          args.at("attempt"), id}).dump();
        if (!seen_[task].insert(key).second) {continue;}
        Item item{std::move(context), {}, {}};
        if (error.empty()) {capture(item);}
        notifications.push_back(std::move(item));
      }
    } else if (request.operation == "end_task") {
      const auto task = args.at("task_id").get<std::string>();
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto it = pending_.begin(); it != pending_.end();) {
        if (it->context.at("task_id") == task && !it->image) {
          notifications.push_back(std::move(*it)); it = pending_.erase(it);
        } else {++it;}
      }
      // Completed keys need only live through their original task.
      seen_.erase(task);
      error = "no_target_image_before_task_end";
    } else if (request.operation == "enable" || request.operation == "disable") {
      std::lock_guard<std::mutex> lock(mutex_);
      enabled_ = request.operation == "enable";
    } else {throw std::invalid_argument("unsupported_operation");}
    for (const auto & item : notifications) {
      publish(item, error.empty() ? (item.image ? "queued" : "waiting_image") :
        request.operation == "end_task" ? "completed" : "unavailable", error);
    }
    if (request.operation == "observe" && error.empty()) {
      // Announce admission before the worker can publish running/completed.
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto & item : notifications) {pending_.push_back(std::move(item));}
    }
    wake_.notify_one();
    response.accepted = true; response.result = "{\"status\":\"accepted\"}";
  } catch (const std::exception & exception) {response.error = exception.what();}
}

void OcrNode::try_submit(sensor_msgs::msg::Image::ConstSharedPtr image,
  const vision_msgs::msg::Detection2DArray & detections) noexcept
{
  // This boundary must never turn an optional OCR error into a YOLO failure.
  try {
    std::vector<Box> boxes;
    boxes.reserve(detections.detections.size());
    for (const auto & d : detections.detections) {
      const auto & b = d.bbox;
      if (!std::isfinite(b.center.position.x) || !std::isfinite(b.center.position.y) ||
        !std::isfinite(b.size_x) || !std::isfinite(b.size_y) || b.size_x <= 0 || b.size_y <= 0) {continue;}
      const int x = static_cast<int>(std::clamp(std::floor(b.center.position.x - b.size_x / 2), 0.0, double(image->width)));
      const int y = static_cast<int>(std::clamp(std::floor(b.center.position.y - b.size_y / 2), 0.0, double(image->height)));
      const int right = static_cast<int>(std::clamp(std::ceil(b.center.position.x + b.size_x / 2), 0.0, double(image->width)));
      const int bottom = static_cast<int>(std::clamp(std::ceil(b.center.position.y + b.size_y / 2), 0.0, double(image->height)));
      if (right > x && bottom > y) {boxes.push_back({d.id, {x, y, right - x, bottom - y}});}
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (quitting_ || !model_error_.empty()) {return;}
      latest_image_ = std::move(image); latest_boxes_ = std::move(boxes);
      for (auto & item : pending_) {if (!item.image) {capture(item);}}
    }
    wake_.notify_one();
  } catch (const std::exception & error) {RCLCPP_ERROR(get_logger(), "OCR snapshot: %s", error.what());}
}

void OcrNode::shutdown()
{
  if (!worker_.joinable()) {return;}
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quitting_ = true; stop_.store(true, std::memory_order_relaxed);
  }
  wake_.notify_one(); worker_.join();
}

void OcrNode::worker_loop()
{
  // Optional models are prepared independently of the original manager/YOLO READY chain.
  std::unique_ptr<OcrEngine> engine;
  try {
    cpu_set_t cpus; CPU_ZERO(&cpus); CPU_SET(0, &cpus);
    const int affinity = pthread_setaffinity_np(pthread_self(), sizeof(cpus), &cpus);
    if (affinity != 0) {throw std::runtime_error(std::string("OCR CPU0 affinity: ") + std::strerror(affinity));}
    engine = std::make_unique<OcrEngine>(config_);
    RCLCPP_INFO(get_logger(), "OCR models ready (CPU0); waiting for target events");
  } catch (const std::exception & error) {
    std::lock_guard<std::mutex> lock(mutex_);
    model_error_ = error.what();
    latest_image_.reset(); latest_boxes_.clear();
    RCLCPP_ERROR(get_logger(), "OCR unavailable: %s", error.what());
  }
  while (true) {
    Item item;
    std::string unavailable;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      const auto runnable = [this](const Item & candidate) {
        return candidate.image || !model_error_.empty();
      };
      wake_.wait(lock, [this, &runnable] {return quitting_ ||
        std::any_of(pending_.begin(), pending_.end(), runnable);});
      if (quitting_) {break;}
      // Missing screenshots remain registrations, not a barrier for captured work.
      const auto next = std::find_if(pending_.begin(), pending_.end(), runnable);
      item = std::move(*next); pending_.erase(next); unavailable = model_error_;
    }
    try {
      if (!unavailable.empty()) {publish(item, "unavailable", unavailable); continue;}
      publish(item, "running");
      process_frame(*engine, item);
    } catch (const std::exception & error) {
      // This item's failure is diagnostic only; do not close YOLO or the business task.
      RCLCPP_ERROR(get_logger(), "OCR task=%s id=%s: %s", item.context.at("task_id").get<std::string>().c_str(),
        item.context.at("target_id").get<std::string>().c_str(), error.what());
      publish(item, "unavailable", error.what());
    }
  }
}

void OcrNode::publish(const Item & item, const std::string & status,
  const std::string & error, Json details)
{
  auto result = item.context; result.erase("keywords");
  result["version"] = 2; result["status"] = status; result["error"] = error;
  result["matched_keyword"] = ""; result["texts"] = Json::array();
  result["truncated"] = false; result["candidates"] = 0; result["recognized"] = 0;
  if (item.image) {
    const auto & image = *item.image;
    result["header"] = {{"frame_id", image.header.frame_id}, {"stamp", {
      {"sec", image.header.stamp.sec}, {"nanosec", image.header.stamp.nanosec}}}};
    result["image_width"] = image.width; result["image_height"] = image.height;
    result["roi"] = {item.roi.x, item.roi.y, item.roi.width, item.roi.height};
  }
  result.update(details);
  std_msgs::msg::String message; message.data = result.dump();
  try {publisher_->publish(message);}
  catch (const std::exception & failure) {RCLCPP_ERROR(get_logger(), "OCR publication: %s", failure.what());}
}

void OcrNode::process_frame(OcrEngine & engine, const Item & item)
{
  const auto started = std::chrono::steady_clock::now();
  const auto & image = *item.image;
  if (image.encoding != sensor_msgs::image_encodings::RGB8 || image.width == 0 || image.height == 0 ||
    image.width > static_cast<uint32_t>(std::numeric_limits<int>::max() / 3) ||
    image.height > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
    image.step < static_cast<uint64_t>(image.width) * 3 ||
    image.data.size() < static_cast<uint64_t>(image.step) * image.height)
  {throw std::invalid_argument("invalid_rgb8_frame");}
  const cv::Mat rgb(static_cast<int>(image.height), static_cast<int>(image.width), CV_8UC3,
    const_cast<uint8_t *>(image.data.data()), image.step);
  const auto output = engine.infer(rgb(item.roi), stop_,
    item.context.at("keywords").get<std::vector<std::string>>());
  if (output.cancelled) {return;}
  Json texts = Json::array();
  for (const auto & text : output.texts) {
    auto polygon = Json::array();
    for (const auto & p : text.polygon) {polygon.push_back({p.x + item.roi.x, p.y + item.roi.y});}
    texts.push_back({{"raw_text", text.raw_text}, {"polygon", std::move(polygon)}, {"rec_score", text.score}});
  }
  const double elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  publish(item, "completed", "", {{"texts", std::move(texts)}, {"matched_keyword", output.matched_keyword},
    {"truncated", output.truncated}, {"candidates", output.candidates}, {"recognized", output.recognized}});
  if (enable_perf_stats_) {RCLCPP_INFO(get_logger(), "OCR id=%s inference_ms=%.1f lines=%zu",
    item.context.at("target_id").get<std::string>().c_str(), elapsed, output.recognized);}
}
}  // namespace k1muse_perception
