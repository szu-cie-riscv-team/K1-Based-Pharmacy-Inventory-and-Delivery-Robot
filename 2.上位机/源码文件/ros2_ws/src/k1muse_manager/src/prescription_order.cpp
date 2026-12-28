#include "k1muse_manager/task_manager_node_impl.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <unistd.h>

namespace k1muse_manager
{
namespace
{
bool numeric_id(const std::string & value)
{
  return !value.empty() && value.find_first_not_of("0123456789")==std::string::npos;
}

Fetch::Goal prescription_goal(const Json & items)
{
  if (!items.is_array() || items.empty()) {throw std::runtime_error("quantity_invalid");}
  Fetch::Goal goal;
  unsigned total=0;
  for (const auto & row:items) {
    const auto & value=row.at("quantity");
    if (!value.is_number_integer() || value<1 || value>255) {throw std::runtime_error("quantity_invalid");}
    k1muse_interfaces::msg::FetchItem item;
    item.drug_name=row.at("drug_name").get<std::string>();
    item.quantity=value.get<unsigned>();
    total+=item.quantity;
    if (total>255) {throw std::runtime_error("quantity_invalid");}
    goal.items.push_back(std::move(item));
  }
  return goal;
}
}

void TaskManagerNode::load_prescriptions(const std::string & config_dir)
{
  prescription_file_=(std::filesystem::path(config_dir)/"prescriptions.json").string();
  try {
    if (!std::filesystem::exists(prescription_file_)) {return;}
    std::ifstream file(prescription_file_);
    auto orders=Json::parse(file);
    if (!orders.is_object()) {throw std::runtime_error("invalid_prescription_file");}
    for (const auto & [number,order]:orders.items()) {
      const auto tail=order.at("phone_tail").get<std::string>();
      const auto goal=prescription_goal(order.at("items"));
      if (!numeric_id(number) || !numeric_id(tail) || tail.size()!=4 ||
          (order.contains("task_id") && order.at("task_id").get<std::string>().empty())) {
        throw std::runtime_error("invalid_prescription_file");
      }
      if (order.contains("delivered")) {
        const auto & delivered=order.at("delivered");
        if (!order.contains("task_id") || !delivered.is_object()) {
          throw std::runtime_error("invalid_prescription_result");
        }
        for (const auto & item:goal.items) {
          const auto & count=delivered.at(item.drug_name);
          if (!count.is_number_integer() || count<0 || count>255) {
            throw std::runtime_error("invalid_prescription_result");
          }
        }
      }
    }
    prescriptions_=std::move(orders);
  } catch (const std::exception & error) {
    prescription_load_error_=error.what();
    RCLCPP_ERROR(get_logger(),"Prescription file: %s",prescription_load_error_.c_str());
  }
}

void TaskManagerNode::save_prescriptions(const Json & orders) const
{
  const auto bytes=orders.dump(2)+"\n";
  auto temporary=prescription_file_+".tmp.XXXXXX";
  const int fd=::mkstemp(temporary.data());
  if (fd<0) {throw std::runtime_error("prescription_save_failed");}
  size_t offset=0;
  while (offset<bytes.size()) {
    const auto count=::write(fd,bytes.data()+offset,bytes.size()-offset);
    if (count<0 && errno==EINTR) {continue;}
    if (count<=0) {break;}
    offset+=static_cast<size_t>(count);
  }
  const bool synced=offset==bytes.size() && ::fsync(fd)==0;
  const bool closed=::close(fd)==0;
  if (!synced || !closed || std::rename(temporary.c_str(),prescription_file_.c_str())!=0) {
    std::remove(temporary.c_str());
    throw std::runtime_error("prescription_save_failed");
  }
}

Json TaskManagerNode::prescription_status(const std::string & number,const Json & order) const
{
  Json reply={{"order_no",number},{"status","unclaimed"}};
  unsigned requested=0;
  for (const auto & item:order.at("items")) {requested+=item.at("quantity").get<unsigned>();}
  if (order.value("manual_picked",false)) {
    reply["status"]="delivered";
    reply["delivered_quantity"]=requested;
    return reply;
  }
  if (!order.contains("task_id")) {return reply;}
  reply["task_id"]=order.at("task_id");
  if (order.contains("delivered")) {
    const auto & delivered=order.at("delivered");
    unsigned actual=0;
    for (const auto & count:delivered) {actual+=count.get<unsigned>();}
    reply["status"]=actual==requested?"delivered":"incomplete";
    reply["delivered_quantity"]=actual;
  } else {
    reply["status"]=active_ && reply.at("task_id")==active_->id?"claiming":"needs_review";
  }
  return reply;
}

Json TaskManagerNode::prescription_control(const std::string & operation,const Json & args)
{
  if (!prescription_load_error_.empty()) {throw std::runtime_error("prescription_file_unavailable");}
  const auto listed_order=[this](const std::string & number,const Json & order) {
    auto row=prescription_status(number,order);
    row["phone_tail"]=order.at("phone_tail");
    row["items"]=order.at("items");
    return row;
  };
  if (operation=="prescription_mark_picked") {
    const auto number=args.at("order_no").get<std::string>();
    auto entry=prescriptions_.find(number);
    if (entry==prescriptions_.end()) {throw std::runtime_error("prescription_not_found");}
    if (!entry->value("manual_picked",false)) {
      if (active_ && active_->prescription_order==number) {throw std::runtime_error("prescription_task_active");}
      (*entry)["manual_picked"]=true;
      try {save_prescriptions(prescriptions_);}
      catch (...) {entry->erase("manual_picked");throw;}
    }
    return listed_order(number,*entry);
  }
  if (operation=="prescription_list" || operation=="prescription_clear_delivered" ||
      operation=="prescription_clear_all") {
    if (operation=="prescription_clear_all" && active_ && !active_->prescription_order.empty()) {
      throw std::runtime_error("prescription_task_active");
    }
    auto orders=Json::array();
    const bool clear_delivered=operation=="prescription_clear_delivered";
    const bool clear_all=operation=="prescription_clear_all";
    auto remaining=clear_delivered?prescriptions_:Json::object();
    for (const auto & [number,order]:prescriptions_.items()) {
      auto row=listed_order(number,order);
      if (clear_delivered && row.at("status")=="delivered") {remaining.erase(number);}
      else if (!clear_all) {orders.push_back(std::move(row));}
    }
    const auto removed=(clear_delivered || clear_all)?prescriptions_.size()-remaining.size():0;
    if (removed) {
      save_prescriptions(remaining);
      prescriptions_=std::move(remaining);
    }
    return {{"orders",std::move(orders)},{"removed",removed}};
  }
  const auto number=args.at("order_no").get<std::string>();
  const auto tail=args.at("phone_tail").get<std::string>();
  if (operation=="prescription_record") {
    if (!numeric_id(number) || !numeric_id(tail) || tail.size()!=4) {
      throw std::runtime_error("invalid_prescription_id");
    }
    const auto & items=args.at("items");
    for (const auto & item:prescription_goal(items).items) {
      if (!drugs_.count(item.drug_name)) {throw std::runtime_error("unsupported_drug: "+item.drug_name);}
    }
    if (prescriptions_.contains(number)) {throw std::runtime_error("prescription_exists");}
    prescriptions_[number]={{"phone_tail",tail},{"items",items}};
    try {save_prescriptions(prescriptions_);}
    catch (...) {prescriptions_.erase(number);throw;}
    return listed_order(number,prescriptions_.at(number));
  }
  auto entry=prescriptions_.find(number);
  if (entry==prescriptions_.end() || entry->at("phone_tail")!=tail) {
    throw std::runtime_error("prescription_not_found");
  }
  if (entry->value("manual_picked",false)) {return prescription_status(number,*entry);}
  if (entry->contains("task_id")) {return prescription_status(number,*entry);}
  if (!config_.delivery.enabled) {throw std::runtime_error("delivery_disabled");}
  if (active_ || prepared_goal_) {throw std::runtime_error("task_busy");}
  const WarehouseTarget * target=nullptr;
  auto task=prepare_fetch(instance_+":prescription:"+number+":"+std::to_string(++prescription_sequence_),
    prescription_goal(entry->at("items")),target);
  task->prescription_order=number;
  (*entry)["task_id"]=task->id;
  try {save_prescriptions(prescriptions_);}
  catch (...) {entry->erase("task_id");throw;}
  start_fetch(std::move(task));
  return prescription_status(number,*entry);
}

void TaskManagerNode::settle_prescription(const Active & task)
{
  auto & order=prescriptions_.at(task.prescription_order);
  auto & delivered=order["delivered"]=Json::object();
  for (const auto & line:task.fetch_lines) {
    delivered[line.result.drug_name]=line.result.delivered_quantity;
  }
  auto result=prescription_status(task.prescription_order,order);
  try {
    save_prescriptions(prescriptions_);
    result["persisted"]=true;
  } catch (const std::exception & error) {
    result["persisted"]=false;
    result["error"]=error.what();
    RCLCPP_ERROR(get_logger(),"Prescription outcome save: %s",error.what());
  }
  last_result_["prescription"]=std::move(result);
}
}  // namespace k1muse_manager
