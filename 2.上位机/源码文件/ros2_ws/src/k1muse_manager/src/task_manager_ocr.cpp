#include "k1muse_manager/task_manager_node_impl.hpp"
#include "k1muse_perception/ocr_text.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <algorithm>

namespace k1muse_manager
{
namespace
{
bool same_ocr_item(const Json & a, const Json & b)
{
  for (const auto key : {"task_id", "shelf_id", "layer", "attempt", "target_id"}) {
    if (a.at(key) != b.at(key)) {return false;}
  }
  return true;
}
}

Json TaskManagerNode::ocr_state() const
{
  Json records = Json::array();
  const auto append = [&](const Json & rows) {
    for (const auto & row : rows) {
      if (active_ && row.at("task_id") == active_->id) {continue;}
      records.push_back(row);
    }
  };
  if (last_result_.contains("ocr")) {append(last_result_.at("ocr"));}
  if (last_survey_result_.is_object() && last_survey_result_.contains("ocr")) {append(last_survey_result_.at("ocr"));}
  if (active_) {for (const auto & row : active_->ocr) {records.push_back(row);}}
  return {{"enabled", enable_ocr_}, {"records", std::move(records)}, {"keyword_errors", ocr_keyword_errors_}};
}

void TaskManagerNode::setup_ocr()
{
  enable_ocr_ = declare_parameter<bool>("enable_ocr", false,
    rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true));
  if (!enable_ocr_) {return;}
  for (auto & entry : ocr_keywords_) {
    for (auto & word : entry.second) {word = k1muse_perception::normalize_ocr_text(word);}
  }
  ocr_control_ = create_client<Control>("/k1muse/perception/ocr/control");
  ocr_pub_ = create_publisher<std_msgs::msg::String>("/k1muse/task/ocr", rclcpp::QoS(1).reliable());
  ocr_sub_ = create_subscription<std_msgs::msg::String>("/k1muse/perception/ocr/observations",
    rclcpp::QoS(10).reliable(), [this](std_msgs::msg::String::ConstSharedPtr message) {
      try {
        auto record = Json::parse(message->data);
        if (record.at("version") == 2) {on_ocr(std::move(record));}
      } catch (const std::exception & error) {RCLCPP_WARN(get_logger(), "OCR observation: %s", error.what());}
    });
}

void TaskManagerNode::observe_ocr(const std::vector<std::string> & ids)
{
  if (!enable_ocr_ || ids.empty()) {return;}
  const auto t = active_;
  const auto * layer = t->is_survey() ? &survey_layer(*t->survey_run) : nullptr;
  const auto * restock = t->restock.get();
  const auto & drug = restock ? restock->drug : layer ? layer->drug : t->drug;
  Json args = {{"task_id", t->id}, {"mode", restock ? "restock" : layer ? "survey" : "fetch"},
    {"shelf_id", restock ? "" : layer ? layer->shelf_id : t->target.shelf_id},
    {"layer", restock ? 0 : layer ? layer->layer : t->target.layer},
    {"attempt", restock ? restock->ocr_attempt : layer ? t->survey_run->attempt : 0},
    {"expected_drug", drug}};
  if (restock) {args["after_stamp_ns"] = t->barrier;}
  auto sorted = ids;
  std::sort(sorted.begin(), sorted.end(), [](const auto & a, const auto & b) {
    return a.size() != b.size() ? a.size() < b.size() : a < b;
  });
  std::vector<Json> registered;
  std::vector<std::string> fresh_ids;
  for (const auto & id : sorted) {
    auto row = args; row["target_id"] = id;
    if (std::any_of(t->ocr.begin(), t->ocr.end(), [&](const Json & old) {return same_ocr_item(old, row);})) {continue;}
    row["status"] = "waiting_image"; row["diagnosis"] = "waiting_image"; row["error"] = "";
    row["matched_keyword"] = ""; row["texts"] = Json::array();
    t->ocr.push_back(row); registered.push_back(row); fresh_ids.push_back(id);
  }
  if (fresh_ids.empty()) {return;}
  const auto unavailable = [this, registered](const std::string & error) {
    for (auto row : registered) {row["status"] = "unavailable"; row["error"] = error; on_ocr(std::move(row));}
  };
  // Neither this request nor its ACK takes Active::Pending or a business permit.
  try {
    const auto invalid = ocr_keyword_errors_.find(drug);
    if (invalid != ocr_keyword_errors_.end()) {unavailable("ocr_keywords: " + invalid->second); return;}
    const auto words = ocr_keywords_.find(drug);
    if (words == ocr_keywords_.end()) {
      if (restock) {args["keywords"] = Json::array({drug});}
      else {unavailable("ocr_keywords_unavailable"); return;}
    } else {
      args["keywords"] = words->second;
    }
    if (!ocr_control_->service_is_ready()) {unavailable("ocr_component_unavailable"); return;}
    args["target_ids"] = fresh_ids;
    auto request = std::make_shared<Control::Request>();
    request->client_id = "task_manager"; request->operation = "observe";
    request->request_id = t->id + "/ocr/" + std::to_string(t->ocr.size()); request->arguments = args.dump();
    for (const auto & row : registered) {on_ocr(row);}
    ocr_control_->async_send_request(request, [unavailable](rclcpp::Client<Control>::SharedFuture future) {
      try {const auto response = future.get(); if (!response->accepted) {unavailable(response->error);}}
      catch (const std::exception & error) {unavailable(error.what());}
    });
  } catch (const std::exception & error) {unavailable(error.what());}
}

void TaskManagerNode::end_ocr(const std::shared_ptr<Active> & task)
{
  if (!enable_ocr_ || task->ocr.empty()) {return;}
  // Original task completion has already been decided. No callback into that flow.
  try {
    if (!ocr_control_->service_is_ready()) {return;}
    auto request = std::make_shared<Control::Request>();
    request->client_id = "task_manager"; request->operation = "end_task";
    request->request_id = task->id + "/ocr/end";
    request->arguments = Json{{"task_id", task->id}}.dump();
    ocr_control_->async_send_request(request, [logger = get_logger()](rclcpp::Client<Control>::SharedFuture future) {
      try {const auto response = future.get(); if (!response->accepted) {RCLCPP_WARN(logger, "OCR end: %s", response->error.c_str());}}
      catch (const std::exception & error) {RCLCPP_WARN(logger, "OCR end: %s", error.what());}
    });
  } catch (const std::exception & error) {RCLCPP_WARN(get_logger(), "OCR end: %s", error.what());}
}

void TaskManagerNode::on_ocr(Json record)
{
  const auto task_id = record.at("task_id").get<std::string>();
  Json * records = nullptr;
  if (active_ && active_->id == task_id) {records = &active_->ocr;}
  else if (last_result_.value("task_id", "") == task_id) {records = &last_result_["ocr"];}
  else if (last_survey_result_.is_object() && last_survey_result_.value("task_id", "") == task_id) {records = &last_survey_result_["ocr"];}
  const auto status = record.at("status").get<std::string>();
  const auto expected = record.at("expected_drug").get<std::string>();
  std::set<std::string> names;
  const auto expected_words = ocr_keywords_.find(expected);
  if (status == "completed" && record.value("error", "").empty()) {
    for (const auto & text : record.at("texts")) {
      const auto comparison = k1muse_perception::normalize_ocr_text(text.at("raw_text").get<std::string>());
      for (const auto & entry : ocr_keywords_) {
        for (const auto & word : entry.second) {
          // A shared ingredient word confirms the requested keyword; it is not
          // separate evidence that another dosage form is on this box.
          if (entry.first != expected && expected_words != ocr_keywords_.end() &&
            std::find(expected_words->second.begin(), expected_words->second.end(), word) != expected_words->second.end()) {continue;}
          if (!word.empty() && comparison.find(word) != std::string::npos) {names.insert(entry.first); break;}
        }
      }
    }
  }
  record["diagnosis"] = status == "unavailable" ? "unavailable" : status != "completed" ? status :
    names.size() > 1 ? "text_conflict" : names.count(expected) ? "matched" :
    !names.empty() ? "suspected_mismatch" : "unconfirmed";
  record["observed_drugs"] = names;
  const bool terminal = status == "completed" || status == "unavailable";
  bool resume_restock = false;
  if (terminal && active_ && active_->restock && record.value("mode", "") == "restock") {
    auto & c = active_->restock->confirm;
    const auto target_id = record.at("target_id").get<std::string>();
    if (c.pending && c.target_id == target_id) {
      c.pending = false;
      c.diagnosis = record.at("diagnosis").get<std::string>();
      const auto calibrated = [this](const std::string & drug) {
        return restock_config_.boxes.count(drug) != 0 &&
          std::any_of(restock_config_.layers.begin(), restock_config_.layers.end(),
            [&](const auto & layer) {return layer.target->drug == drug;});
      };
      if (c.diagnosis == "matched" && calibrated(expected)) {
        c.drug = expected;
        c.source = "ocr_confirmed";
      } else if (names.size() == 1 && calibrated(*names.begin())) {
        // OCR read exactly one known drug name. Trust the printed name: it
        // confirms the YOLO label or corrects a misclassified box.
        c.drug = *names.begin();
        c.source = c.drug == expected ? "ocr_confirmed" : "ocr_corrected";
      } else {
        // Unconfirmed, conflicting or unavailable OCR keeps the YOLO candidate.
        c.drug = c.expected_drug;
      }
      Json observed = Json::array();
      for (const auto & name : names) {observed.push_back(name);}
      event("restock_ocr_confirm", "target=" + c.target_id + " expected=" + c.expected_drug +
        " observed=" + observed.dump() + " drug=" + c.drug + " diagnosis=" + c.diagnosis +
        " source=" + c.source);
      resume_restock = active_->phase == Phase::RestockOcrConfirm;
    }
  }
  for (auto & text : record["texts"]) {text.erase("polygon");}
  // Retain small text records, never model buffers/images or motion inputs.
  if (records) {
    const auto found = std::find_if(records->begin(), records->end(), [&](const Json & row) {return same_ocr_item(row, record);});
    if (found != records->end()) {*found = record;}
    else {records = nullptr;}
  }
  if (status == "completed" || status == "unavailable") {
    RCLCPP_INFO(get_logger(), "OCR task=%s shelf=%s layer=%d id=%s expected=%s diagnosis=%s texts=%s error=%s%s",
      task_id.c_str(), record.at("shelf_id").get<std::string>().c_str(), record.at("layer").get<int>(),
      record.at("target_id").get<std::string>().c_str(), expected.c_str(), record.at("diagnosis").get<std::string>().c_str(),
      record.at("texts").dump().c_str(), record.value("error", "").c_str(), records ? "" : " (retired task)");
  }
  if (records) {
    std_msgs::msg::String message; message.data = ocr_state().dump();
    try {ocr_pub_->publish(message);}
    catch (const std::exception & error) {RCLCPP_WARN(get_logger(), "OCR display publication: %s", error.what());}
  }
  if (resume_restock && active_ && active_->restock &&
    active_->phase == Phase::RestockOcrConfirm && !active_->restock->confirm.pending) {
    cancel_deadline();
    advance_restock();
  }
}
}  // namespace k1muse_manager
