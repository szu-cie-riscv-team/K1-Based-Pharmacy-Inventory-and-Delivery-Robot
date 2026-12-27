#pragma once
#include <k1muse_interfaces/srv/web_request.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <nlohmann/json.hpp>
#include <set>

// Unit peer for task_manager's handoff/release contract. Full coordination is
// exercised with the actual manager in test_inference_control.
class IntentPeer
{
  using Control = k1muse_interfaces::srv::WebRequest;
public:
  explicit IntentPeer(const std::shared_ptr<rclcpp::Node> & node)
  : client_(node->create_client<Control>("/k1muse/voice/intent/control"))
  {
    completion_ = node->create_service<Control>("/k1muse/task/inference/control",
      [this](std::shared_ptr<rmw_request_id_t> header, Control::Request::SharedPtr request) {
        auto response = std::make_shared<Control::Response>();
        response->operation_id = request->request_id;
        const bool acquire = request->operation == "acquire";
        response->accepted = request->operation == "release" || acquire;
        response->result = acquire ? "{\"granted\":true}" : "{\"status\":\"succeeded\"}";
        if (request->operation == "release") {
          if (hold_completion) {held_header_ = header; held_response_ = response; return;}
        }
        completion_->send_response(*header, *response);
      });
    status_ = node->create_subscription<std_msgs::msg::String>("/k1muse/voice/intent/status",
      rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::String::ConstSharedPtr message) {
        const auto state = nlohmann::json::parse(message->data);
        const auto done = state.value("completion", nlohmann::json::object());
        if (done.value("status", "") == "acknowledged") {inflight_.erase(done.value("work_id", ""));}
      });
  }
  bool hold_completion{false};
  void acknowledge_completion()
  {
    hold_completion = false;
    if (held_header_) {completion_->send_response(*held_header_, *held_response_);held_header_.reset();}
  }
  bool ready() const {return client_->service_is_ready();}
  bool idle() const {return inflight_.empty();}
  void submit(const std_msgs::msg::String & text)
  {
    auto request = std::make_shared<Control::Request>();
    request->client_id = "task_manager"; request->operation = "accept_transcript";
    request->request_id = "unit_" + std::to_string(++sequence_);
    const auto id = request->request_id; inflight_.insert(id);
    request->arguments = nlohmann::json{{"work_id", id}, {"text", text.data}}.dump();
    client_->async_send_request(request, [this, id](rclcpp::Client<Control>::SharedFuture future) {
      if (!future.get()->accepted) {inflight_.erase(id);}
    });
  }
private:
  std::shared_ptr<rmw_request_id_t> held_header_;
  Control::Response::SharedPtr held_response_;
  uint64_t sequence_{0};
  std::set<std::string> inflight_;
  rclcpp::Client<Control>::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Service<Control>::SharedPtr completion_;
};
