// P03 replaces the removed fixed-cell configuration contract. Full motion tests
// are outside these startup/configuration checks; they do not send real ARM/LIFT commands.
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <thread>
#include <cstdlib>
#include <unistd.h>
#include "k1muse_manager/task_manager_node_impl.hpp"

using namespace k1muse_manager;
namespace k1muse_manager
{
class FetchStartupTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    const auto env = std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    std::string pattern = std::string(env ? env : "/tmp") + "/warehouse-startup-XXXXXX";
    ASSERT_NE(::mkdtemp(pattern.data()), nullptr); dir = pattern;
    std::ifstream fixture(K1MUSE_WAREHOUSE_FIXTURE);
    document = Json::parse(fixture).at("document");
    int marker_id=0; for(auto & shelf:document["layout"]["shelves"]) for(auto & level:shelf["levels"]) for(const auto side:{"left","right"}) if(!level["qr"][side].is_null()) level["qr"][side]["marker_id"]=marker_id++;
    for(auto & shelf:document["layout"]["shelves"]) for(auto & level:shelf["levels"]) {
      if(level.contains("fetch") && level["fetch"].is_object()) {level["fetch"]["grasp"]="front";}
    }
    cfg = YAML::LoadFile(std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR) + "/fetch.default.yaml");
    cfg["enabled"] = true; cfg["calibration_confirmed"] = true;
    cfg["route"]["return_point"] = "origin";
    cfg["geometry"]["color_optical_origin_xy_in_base_m"] = YAML::Load("[0.14,-0.025]");
    // Synthetic optical rotation, not a physical installation constant.
    cfg["geometry"]["color_optical_to_base_quaternion_xyzw"] = YAML::Load("[0.5,-0.5,0.5,-0.5]");
    for (const auto name : {"front", "top"}) {
      auto p = cfg["grasp"][name]; p["calibration_confirmed"] = true;
      p["surface_to_tcp_xyz"] = YAML::Load("[0,0,0]");
      p["pose_min_xyz"] = YAML::Load("[-1,-1,-1]"); p["pose_max_xyz"] = YAML::Load("[1,1,1]");
      p["poses"]["ready"] = YAML::Load("[0.1,0,0.1,0,0]");
      p["poses"]["carry"] = YAML::Load("[0.1,0,0.1,0,0]");
    }
    save_config(); save_document();
    peer = std::make_shared<rclcpp::Node>("warehouse_startup_peer");
    gate = peer->create_service<Control>("/k1muse/web/navigation/control",
      [this](Control::Request::SharedPtr, Control::Response::SharedPtr res) {
        res->accepted = true;
        res->result = Json{{"stopped",true},{"odom_stamp_ns",peer->now().nanoseconds()}}.dump();
      });
    nav_server = rclcpp_action::create_server<Nav>(peer, "/navigate_to_pose",
      [](const auto &, auto) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](auto handle) {navigation = handle;});
    arm_pub = peer->create_publisher<ArmStatus>("/k1muse/arm/status", 1);
    chassis_pub = peer->create_publisher<ChassisStatus>("/k1muse/chassis/status", 1);
    lift_pub = peer->create_publisher<LiftStatus>("/k1muse/lift/status", 1);
    odom_pub = peer->create_publisher<Odom>("/odom", 1);
    timer = peer->create_wall_timer(std::chrono::milliseconds(20), [this] {
      ArmStatus arm; arm.header.stamp = peer->now(); arm.current_x = .1; arm.current_z = .1;arm.has_fault=arm_fault;
      ChassisStatus chassis; chassis.header.stamp = peer->now();
      LiftStatus lift; lift.header.stamp = peer->now(); lift.is_homed = true; lift.current_z = .1; lift.has_fault = lift_fault;
      Odom odom; odom.header.stamp = peer->now(); odom.header.frame_id = "odom";
      odom.child_frame_id = "base_link"; odom.pose.pose.orientation.w = 1;
      arm_pub->publish(arm); chassis_pub->publish(chassis); lift_pub->publish(lift); odom_pub->publish(odom);
    });
    executor.add_node(peer);
  }
  void TearDown() override
  {
    stop(); executor.remove_node(peer); peer.reset(); std::filesystem::remove_all(dir);
  }
  void save_config() {std::ofstream file(dir + "/fetch.yaml"); file << cfg;}
  void save_document() {std::ofstream file(dir + "/warehouse.json"); file << document.dump();}
  bool until(const std::function<bool()> & condition)
  {
    const auto end = Clock::now() + std::chrono::seconds(3);
    while (Clock::now() < end) {
      executor.spin_some(); if (condition()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return condition();
  }
  void start()
  {
    rclcpp::NodeOptions options; options.parameter_overrides({
      rclcpp::Parameter("fetch_config_file", dir + "/fetch.yaml"),
      rclcpp::Parameter("warehouse_config_file", dir + "/warehouse.json"),
      rclcpp::Parameter("config_dir", dir),
      rclcpp::Parameter("drug_catalog_file", std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR) + "/drug_catalog.yaml"),
      rclcpp::Parameter("inference_auto_initialize", false)});
    manager = make_task_manager_node(options); executor.add_node(manager);
    control = peer->create_client<Control>("/k1muse/task/control");
    nav_control = peer->create_client<Control>("/k1muse/task/navigation/control");
    fetch = rclcpp_action::create_client<Fetch>(peer, "/k1muse/task/fetch_drug");
    navigate = rclcpp_action::create_client<Task>(peer, "/k1muse/task/navigate");
    ASSERT_TRUE(until([this] {return control->service_is_ready() && nav_control->service_is_ready() &&
      fetch->action_server_is_ready() && navigate->action_server_is_ready();}));
  }
  void stop()
  {
    if (manager) {executor.remove_node(manager); manager.reset();}
    control.reset(); nav_control.reset(); fetch.reset(); navigate.reset();
  }
  Control::Response call(const std::string & op, Json args = Json::object(), bool nav = false)
  {
    auto request = std::make_shared<Control::Request>(); request->operation = op; request->arguments = args.dump();
    auto future = (nav ? nav_control : control)->async_send_request(request);
    EXPECT_TRUE(until([&] {return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}));
    return *future.get();
  }
  Json inspect() {return Json::parse(call("inspect").result);}
  Json tasks() const
  {
    return {{"origin", {{"x", 0.}, {"y", 0.}, {"yaw", 0.}}},
      {"货架 A", {{"x", 1.}, {"y", 1.}, {"yaw", 1.5707963267948966}}}};
  }
  void prepare(Json points, const std::string & map = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef")
  {
    const auto context = Json::parse(call("get_context", {}, true).result);
    const auto next = "context-" + std::to_string(++context_sequence);
    ASSERT_TRUE(call("suspend", {{"expected_context_id", context["context_id"]},
      {"next_context_id", next}, {"web_boot_id", "web"}, {"cancel_navigation", false}}, true).accepted);
    ASSERT_TRUE(call("configure", {{"context_id", next}, {"manager_instance", context["manager_instance"]},
      {"web_boot_id", "web"}, {"map_id", map}, {"ready", true}, {"tasks", points}}, true).accepted);
  }
  void confirm_empty()
  {
    ASSERT_TRUE(until([this] {return call("confirm_empty", {{"confirmed", true}}).accepted;}));
  }
  void latest_best_effort_odom()
  {
    start();auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    odom_pub=peer->create_publisher<Odom>("/odom",rclcpp::SensorDataQoS().keep_last(1));
    impl->odom_.reset();
    ASSERT_TRUE(until([&]{return impl->stopped();}));
    EXPECT_TRUE(inspect()["feedback"]["stopped"].get<bool>());
    auto stale=std::make_shared<Odom>(*impl->odom_);
    stale->header.stamp=impl->now()-rclcpp::Duration::from_seconds(1);
    impl->odom_=stale;EXPECT_FALSE(impl->stopped());
  }
  void uncommitted_admission(bool is_fetch)
  {
    start(); prepare(tasks()); confirm_empty();
    auto impl = std::static_pointer_cast<TaskManagerNode>(manager);
    // The response-send timeout returns before handle_accepted in Humble.
    // Exercise that boundary directly; no fake robot/full-flow execution.
    auto arm = rclcpp_action::create_server<Arm>(peer, "/k1muse/arm/command",
      [](const auto &, auto) {return rclcpp_action::GoalResponse::REJECT;},
      [](auto) {return rclcpp_action::CancelResponse::REJECT;}, [](auto) {});
    auto lift = rclcpp_action::create_server<Lift>(peer, "/k1muse/lift/command",
      [](const auto &, auto) {return rclcpp_action::GoalResponse::REJECT;},
      [](auto) {return rclcpp_action::CancelResponse::REJECT;}, [](auto) {});
    ASSERT_TRUE(until([&] {return impl->arm_client_->action_server_is_ready() &&
      impl->lift_client_->action_server_is_ready() && impl->hardware_ok() && impl->stopped();}));
    rclcpp_action::GoalUUID id{}; id[0] = 1;
    Fetch::Goal fetch_goal;fetch_goal.items.emplace_back();fetch_goal.items[0].quantity=1; fetch_goal.items[0].drug_name = "酒精";
    Task::Goal nav_goal; nav_goal.task_name = "origin";
    EXPECT_EQ(is_fetch ? impl->admit_fetch(id, fetch_goal) : impl->admit(id, nav_goal),
      rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
    const auto candidate = impl->prepared_goal_; ASSERT_TRUE(candidate);
    EXPECT_FALSE(inspect()["busy"].get<bool>());
    EXPECT_FALSE(impl->active_); EXPECT_FALSE(navigation);
    EXPECT_FALSE(impl->task_deadline_); EXPECT_FALSE(impl->deadline_);
    // No accepted callback: another validated request must replace the orphan.
    id[0] = 2;
    EXPECT_EQ(impl->admit(id, nav_goal), rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
    EXPECT_NE(impl->prepared_goal_, candidate); EXPECT_FALSE(impl->active_);
    // A real accepted callback still commits ownership and propagates results.
    auto sent = navigate->async_send_goal(nav_goal);
    ASSERT_TRUE(until([&] {return sent.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}));
    ASSERT_TRUE(sent.get()); EXPECT_FALSE(impl->prepared_goal_);
    EXPECT_TRUE(inspect()["busy"].get<bool>());
    EXPECT_EQ(impl->admit_fetch(id, fetch_goal), rclcpp_action::GoalResponse::REJECT);
    auto result = navigate->async_get_result(sent.get());
    ASSERT_TRUE(until([this] {return bool(navigation);}));
    navigation->succeed(std::make_shared<Nav::Result>());
    ASSERT_TRUE(until([&] {return result.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}));
    EXPECT_EQ(result.get().code, Code::SUCCEEDED);
    EXPECT_FALSE(inspect()["busy"].get<bool>());
  }
  void inference_ready_resumes_business_navigation()
  {
    start(); prepare(tasks()); confirm_empty();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto h){auto r=std::make_shared<Arm::Result>();r->result=3;h->succeed(r);});
    auto lift=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    auto inference=peer->create_client<Control>("/k1muse/task/inference/control");
    auto prepare_voice=[&](const std::string & role,Control::Request::SharedPtr req,Control::Response::SharedPtr res) {
      res->accepted=true;res->result="{\"status\":\"running\"}";
      auto release=std::make_shared<Control::Request>();release->operation="release";release->client_id=role;
      release->arguments=Json{{"work_id",Json::parse(req->arguments).at("work_id")},{"outcome","succeeded"}}.dump();
      inference->async_send_request(release);
    };
    auto input=peer->create_service<Control>("/k1muse/voice/input/control",
      [&](Control::Request::SharedPtr req,Control::Response::SharedPtr res){prepare_voice("voice_input",req,res);});
    auto intent=peer->create_service<Control>("/k1muse/voice/intent/control",
      [&](Control::Request::SharedPtr req,Control::Response::SharedPtr res){prepare_voice("voice_command",req,res);});
    using Listening=std_srvs::srv::SetBool;
    std::shared_ptr<rmw_request_id_t> paused_input;
    auto listening=peer->create_service<Listening>("/k1muse/voice/input/set_listening",
      [&](rclcpp::Service<Listening>::SharedPtr service,std::shared_ptr<rmw_request_id_t> header,Listening::Request::SharedPtr req) {
        if(!req->data) {paused_input=header;return;}
        Listening::Response reply;reply.success=true;service->send_response(*header,reply);
      });
    Json inference_state=Json::object();
    auto state=peer->create_subscription<std_msgs::msg::String>("/k1muse/task/inference/status",
      rclcpp::QoS(1).reliable().transient_local(),[&](std_msgs::msg::String::ConstSharedPtr m){inference_state=Json::parse(m->data);});
    ASSERT_TRUE(until([&]{return inference->service_is_ready() && impl->arm_client_->action_server_is_ready() &&
      impl->lift_client_->action_server_is_ready() && impl->hardware_ok();}));
    auto init=std::make_shared<Control::Request>();init->operation="initialize";
    init->arguments="{\"enable_voice\":true,\"enable_yolo\":false}";
    auto initialized=inference->async_send_request(init);
    ASSERT_TRUE(until([&]{return inference_state.value("phase","")=="wake_wait";}));
    Fetch::Goal goal;goal.items.emplace_back();goal.items[0].quantity=1;goal.items[0].drug_name="酒精";
    auto sent=fetch->async_send_goal(goal);
    ASSERT_TRUE(until([&]{return sent.wait_for(std::chrono::seconds(0))==std::future_status::ready && paused_input &&
      impl->active_ && impl->active_->waiting_permit;}));
    ASSERT_TRUE(sent.get());ASSERT_TRUE(until([&]{return impl->active_->arm_prepared;}));ASSERT_TRUE(impl->active_->nav_active);EXPECT_FALSE(navigation);
    Listening::Response stopped;stopped.success=true;listening->send_response(*paused_input,stopped);
    ASSERT_TRUE(until([&]{return bool(navigation);})) << "idle must resume the pending navigation leg";
    EXPECT_FALSE(impl->active_->waiting_permit);EXPECT_TRUE(impl->active_->sent);
  }
  void current_admission()
  {
    using Holding=TaskManagerNode::Holding;
    start(); prepare(tasks()); confirm_empty();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    auto lift=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    ASSERT_TRUE(until([&]{return impl->arm_client_->action_server_is_ready() &&
      impl->lift_client_->action_server_is_ready() && impl->stopped();}));
    EXPECT_TRUE(inspect()["fetch_admission"]["酒精"]["ready"].get<bool>());
    const auto rejected=[&](const std::string & reason) {
      const auto snapshot=inspect();EXPECT_TRUE(snapshot["fetch_available"].get<bool>());
      EXPECT_FALSE(snapshot["fetch_admission"]["酒精"]["ready"].get<bool>());
      EXPECT_EQ(snapshot["fetch_admission"]["酒精"]["reason"],reason);
      rclcpp_action::GoalUUID id{};Fetch::Goal goal;goal.items.emplace_back();goal.items[0].quantity=1;goal.items[0].drug_name="酒精";
      EXPECT_EQ(impl->admit_fetch(id,goal),rclcpp_action::GoalResponse::REJECT);
      EXPECT_EQ(inspect()["last_fetch_rejection"]["reason"],reason);
      EXPECT_FALSE(impl->active_);EXPECT_FALSE(navigation);
    };
    impl->holding_=Holding::Confirmed;rejected("holding_confirmed");
    impl->holding_=Holding::Unknown;rejected("holding_unknown");
    impl->holding_=Holding::Empty;impl->motion_inhibited_=true;rejected("motion_inhibited");
    impl->motion_inhibited_=false;impl->recovery_pending_=true;rejected("recovery_pending");
    impl->recovery_pending_=false;impl->config_.front.poses["ready"][0]=.8;
    EXPECT_EQ(impl->fetch_admission_error(impl->warehouse_.select("酒精",!impl->config_.no_qr,impl->config_.grasp_mode)),"");
  }
  void quantity_admission()
  {
    start();prepare(tasks());confirm_empty();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    auto lift=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    ASSERT_TRUE(until([&]{return impl->arm_client_->action_server_is_ready() && impl->lift_client_->action_server_is_ready() && impl->hardware_ok();}));
    const auto * target=impl->warehouse_.select("酒精",true,"front");ASSERT_TRUE(target);
    rclcpp_action::GoalUUID id{};Fetch::Goal goal;goal.items.emplace_back();goal.items[0].quantity=1;goal.items[0].drug_name="酒精";goal.items[0].quantity=3;
    const auto check=[&] {
      EXPECT_EQ(impl->admit_fetch(id,goal),rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
      ASSERT_TRUE(impl->prepared_goal_);EXPECT_EQ(impl->prepared_goal_->planned_quantity,3);
      EXPECT_EQ(impl->prepared_goal_->requested_quantity,3);
    };
    check();
    for(int stock:{0,1,2,3}) {
      impl->inventory_.set_inventory_quantity(target->shelf_id,target->layer,target->drug,stock);
      check();
      EXPECT_TRUE(inspect()["fetch_admission"]["酒精"]["ready"].get<bool>());
    }
    impl->inventory_.set_inventory_quantity(target->shelf_id,target->layer,target->drug,0);
    goal.items.resize(3);
    goal.items[0].quantity=1;goal.items[1].drug_name="感冒灵颗粒";goal.items[1].quantity=1;
    goal.items[2]=goal.items[0];
    EXPECT_EQ(impl->admit_fetch(id,goal),rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
    auto batch=impl->prepared_goal_;ASSERT_TRUE(batch);ASSERT_EQ(batch->fetch_lines.size(),2u);
    EXPECT_EQ(batch->requested_quantity,3);EXPECT_EQ(batch->planned_quantity,3);
    EXPECT_EQ(batch->fetch_lines[0].result.requested_quantity,2);
    EXPECT_TRUE(batch->fetch_lines[0].result.reason.empty());
    EXPECT_EQ(batch->fetch_index,0u);EXPECT_EQ(batch->target.layer,1);
    goal.items[2].quantity=2;
    const bool delivery=impl->config_.delivery.enabled;
    impl->config_.delivery.enabled=false;
    EXPECT_EQ(impl->admit_fetch(id,goal),rclcpp_action::GoalResponse::REJECT);
    impl->config_.delivery.enabled=delivery;
    batch->planned_quantity=5;
    for(size_t slot:{2u,1u,0u,2u,0u}) {
      EXPECT_EQ(batch->fetch_slot(),slot);
      ++batch->fetched_quantity;
      if(slot==0) {batch->delivered_quantity=batch->fetched_quantity;}
    }
    EXPECT_EQ(batch->onboard(),0);
    goal.items[2].quantity=255;
    EXPECT_EQ(impl->admit_fetch(id,goal),rclcpp_action::GoalResponse::REJECT);
    EXPECT_EQ(impl->last_fetch_rejection_["reason"],"quantity_invalid");
    for(const auto & row:impl->warehouse_.targets) {
      if(!row.drug.empty()) {impl->inventory_.set_inventory_quantity(row.shelf_id,row.layer,row.drug,0);}
    }
    EXPECT_TRUE(inspect()["fetch_ready"].get<bool>()); // Even all-zero stock permits common preparation.
    impl->left_holding_=TaskManagerNode::Holding::Confirmed;
    EXPECT_EQ(impl->fetch_admission_error(target),"transport_not_empty");
    impl->left_holding_=TaskManagerNode::Holding::Empty;

    batch->prescription_order="test-shortage";
    batch->phase=TaskManagerNode::Phase::NextTarget;
    impl->active_=batch;
    impl->advance_fetch();
    EXPECT_EQ(batch->fetch_lines[0].result.reason,"shelf_end");
    EXPECT_EQ(batch->fetch_index,1u);
    EXPECT_EQ(batch->drug,"感冒灵颗粒");
    EXPECT_EQ(batch->fetched_quantity,0);
  }
  void restock_uses_synced_warehouse_geometry()
  {
    cfg["geometry"]["lift_zero_height_m"]=.222;
    auto restock=cfg["restock"];restock["enabled"]=true;
    restock["platform"]=YAML::Load("{pick_area_m: [-.25,.25,-.30,0.], surface_z_m: -.03}");
    restock["depth"]=YAML::Load("{cell_m: .01, evidence_margin_m: .01}");
    restock["placement_margin_m"]=.03;
    restock["layers"]=YAML::Load("[{shelf_id: A, layer: 1, front_edge_y_m: 0.01}, {shelf_id: A, layer: 12, front_edge_y_m: 0.0}]");
    restock["yolo_drug_map"]=YAML::Load("{ganmaoling: 感冒灵颗粒, jiujing: 酒精}");
    auto & level=document["layout"]["shelves"][0]["levels"][1];
    level["qr"]["left"]["x_m"]=0.;
    level["qr"]["right"]["x_m"]=.5;
    save_config();save_document();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    const auto & loaded=impl->restock_config_;
    ASSERT_TRUE(loaded.error.empty())<<loaded.error;
    ASSERT_EQ(loaded.layers.size(),2u);
    EXPECT_DOUBLE_EQ(loaded.min_camera_to_marker,impl->config_.delivery.distance);
    EXPECT_DOUBLE_EQ(loaded.alignment_tolerance,.02);
    EXPECT_DOUBLE_EQ(loaded.alignment_yaw_tolerance,.08);
    EXPECT_EQ(loaded.layers[0].target->drug,"酒精");
    EXPECT_NEAR(loaded.layers[0].front_edge_y,.01,1e-9);
    EXPECT_NEAR(loaded.layers[0].observe_lift,.138,1e-9);
    EXPECT_NEAR(loaded.layers[0].place_lift,.053,1e-9);
    EXPECT_EQ(loaded.boxes.at("酒精").size,loaded.boxes.at("感冒灵颗粒").size);
    EXPECT_NEAR(loaded.layers[1].band[0],.05,1e-9);
    EXPECT_NEAR(loaded.layers[1].band[1],.45,1e-9);
    EXPECT_NEAR(loaded.layers[1].observe_lift,.438,1e-9);
    EXPECT_NEAR(loaded.layers[1].place_lift,.353,1e-9);
    EXPECT_NEAR(loaded.layers[1].release_y,.035,1e-9);
    EXPECT_NEAR(loaded.layers[1].place_distance,.405406,1e-9);
    EXPECT_EQ(loaded.boxes.at("感冒灵颗粒").size,(Point3{.05,.05,.05}));

    level["height_m"]=.3;
    level["qr"]["left"]["z_m"]=level["qr"]["right"]["z_m"]=.3;
    level["qr"]["left"]["x_m"]=.02;
    level["qr"]["right"]["x_m"]=.46;
    document["revision"]=2;save_document();
    EXPECT_NEAR(loaded.layers[1].observe_lift,.438,1e-9);
    cfg["grasp"]["front"]["preferred_tcp_xyz"]=YAML::Load("[.35,0,.10]");
    restock["platform"]["min_camera_to_marker_m"]=.25;save_config();
    stop();start();impl=std::static_pointer_cast<TaskManagerNode>(manager);
    const auto & synced=impl->restock_config_;
    EXPECT_DOUBLE_EQ(synced.min_camera_to_marker,.25);
    EXPECT_EQ(impl->config_.front.preferred_tcp,(Point3{.35,0,.10}));
    ASSERT_TRUE(synced.error.empty())<<synced.error;
    ASSERT_EQ(synced.layers.size(),2u);
    EXPECT_NEAR(synced.layers[1].band[0],.07,1e-9);
    EXPECT_NEAR(synced.layers[1].band[1],.41,1e-9);
    EXPECT_NEAR(synced.layers[1].observe_lift,.138,1e-9);
    EXPECT_NEAR(synced.layers[1].place_lift,.053,1e-9);

    restock["layers"][1].remove("front_edge_y_m");
    save_config();stop();start();impl=std::static_pointer_cast<TaskManagerNode>(manager);
    EXPECT_EQ(impl->restock_config_.error,"restock front edge not confirmed: A/12");
  }
  void delivery_config(int id=49)
  {
    auto d=cfg["delivery"];d["enabled"]=true;d["marker_id"]=id;
    d["release_offsets_m"]["hand"]=YAML::Load("[-0.30,0,-0.04]");
    d["release_offsets_m"]["right"]=YAML::Load("[-0.30,-0.07,-0.04]");
    d["release_offsets_m"]["left"]=YAML::Load("[-0.30,0.07,-0.04]");
    save_config();
  }
  void prescription_round_trip()
  {
    delivery_config();
    start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    auto points=tasks();
    points["LandingPlatform"]=points.at("origin");
    prepare(points);
    confirm_empty();
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto) {return rclcpp_action::CancelResponse::REJECT;},[](auto) {});
    auto lift=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto) {return rclcpp_action::GoalResponse::REJECT;},
      [](auto) {return rclcpp_action::CancelResponse::REJECT;},[](auto) {});
    ASSERT_TRUE(until([&] {return impl->arm_client_->action_server_is_ready() &&
      impl->lift_client_->action_server_is_ready() && impl->hardware_ok() && impl->stopped();}));
    const Json claim={{"order_no","0123"},{"phone_tail","0086"}};
    auto record=claim;
    record["items"]=Json::array({{{"drug_name","酒精"},{"quantity",1}}});
    EXPECT_TRUE(call("prescription_record",record).accepted);
    EXPECT_FALSE(inspect()["busy"].get<bool>());
    auto wrong=claim;wrong["phone_tail"]="0087";
    EXPECT_EQ(call("prescription_claim",wrong).error,"prescription_not_found");
    const auto accepted=call("prescription_claim",claim);
    ASSERT_TRUE(accepted.accepted)<<accepted.error;
    const auto acknowledged=Json::parse(accepted.result);
    EXPECT_EQ(acknowledged.at("status"),"claiming");
    EXPECT_EQ(Json::parse(call("prescription_claim",claim).result),acknowledged);
    auto task=impl->active_;
    ASSERT_TRUE(task);
    EXPECT_FALSE(task->fetch);
    EXPECT_EQ(task->fetch_lines.front().result.drug_name,"酒精");
    // Inject the existing offload callback and later return error independently.
    task->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    task->delivery_run->sources={0};
    impl->cargo_drugs_[0]="酒精";
    impl->complete_delivery_item();
    task->pending=TaskManagerNode::Pending::None;
    task->posture=TaskManagerNode::Posture::None;
    task->business_reserved=false;
    task->error="return_failed";
    impl->finish_fetch();
    ASSERT_TRUE(until([&] {return !impl->active_;}));
    const auto done=inspect().at("prescription");
    EXPECT_EQ(done.at("status"),"delivered");
    EXPECT_EQ(done.at("delivered_quantity"),1);
    stop();
    start();
    auto repeated=call("prescription_claim",claim);
    ASSERT_TRUE(repeated.accepted);
    EXPECT_EQ(Json::parse(repeated.result).at("task_id"),acknowledged.at("task_id"));
    EXPECT_EQ(Json::parse(repeated.result).at("status"),"delivered");
    EXPECT_FALSE(inspect()["busy"].get<bool>());
    auto waiting=record;
    waiting["order_no"]="0456";
    ASSERT_TRUE(call("prescription_record",waiting).accepted);
    impl=std::static_pointer_cast<TaskManagerNode>(manager);
    impl->prescriptions_["0789"]={{"phone_tail","0086"},{"items",record.at("items")},
      {"task_id","incomplete-task"},{"delivered",{{"酒精",0}}}};
    const auto list=call("prescription_list");
    ASSERT_TRUE(list.accepted)<<list.error;
    const auto all=Json::parse(list.result).at("orders");
    ASSERT_EQ(all.size(),3u);
    EXPECT_EQ(all.at(0).at("status"),"delivered");
    EXPECT_EQ(all.at(0).at("phone_tail"),"0086");
    const auto cleared=call("prescription_clear_delivered");
    ASSERT_TRUE(cleared.accepted)<<cleared.error;
    const auto rest=Json::parse(cleared.result);
    EXPECT_EQ(rest.at("removed"),1);
    ASSERT_EQ(rest.at("orders").size(),2u);
    EXPECT_EQ(rest.at("orders").at(0).at("status"),"unclaimed");
    EXPECT_EQ(rest.at("orders").at(1).at("status"),"incomplete");
    stop();start();
    EXPECT_EQ(call("prescription_claim",claim).error,"prescription_not_found");
    ASSERT_TRUE(call("prescription_record",record).accepted);
    EXPECT_EQ(Json::parse(call("prescription_list").result).at("orders").size(),3u);
    const auto picked=call("prescription_mark_picked",{{"order_no","0456"}});
    ASSERT_TRUE(picked.accepted)<<picked.error;
    EXPECT_EQ(Json::parse(picked.result).at("status"),"delivered");
    auto picked_claim=claim;picked_claim["order_no"]="0456";
    const auto manual_repeat=call("prescription_claim",picked_claim);
    ASSERT_TRUE(manual_repeat.accepted)<<manual_repeat.error;
    EXPECT_EQ(Json::parse(manual_repeat.result).at("status"),"delivered");
    const auto picked_incomplete=call("prescription_mark_picked",{{"order_no","0789"}});
    ASSERT_TRUE(picked_incomplete.accepted)<<picked_incomplete.error;
    EXPECT_EQ(Json::parse(picked_incomplete.result).at("status"),"delivered");
    const auto cleared_all=call("prescription_clear_all");
    ASSERT_TRUE(cleared_all.accepted)<<cleared_all.error;
    EXPECT_EQ(Json::parse(cleared_all.result).at("removed"),3);
    EXPECT_TRUE(Json::parse(call("prescription_list").result).at("orders").empty());
  }
  void restock_alignment_until_in_band()
  {
    delivery_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    ASSERT_TRUE(until([&]{return impl->hardware_ok() && impl->stopped();}));
    using Phase=TaskManagerNode::Phase;
    auto t=std::make_shared<TaskManagerNode::Active>();
    t->kind=TaskManagerNode::TaskKind::Restock;t->phase=Phase::RestockAlign;
    t->restock=std::make_unique<TaskManagerNode::RestockRun>();
    impl->tf_buffer_=std::make_unique<tf2_ros::Buffer>(impl->get_clock());
    impl->active_=t;t->pose.header.frame_id="odom";t->image_frame="arm_base";
    t->blocked=true;t->local_open=true; // Inspect requested deltas without dispatching motion.
    impl->config_.geometry.camera_rotation=std::array<double,4>{0,0,0,1};
    impl->config_.geometry.camera_xy=std::array<double,2>{0,0};
    const auto observe=[&](double dx,double yaw) {
      t->pose.pose.orientation.z=std::sin(yaw/2);t->pose.pose.orientation.w=std::cos(yaw/2);
      auto msg=std::make_shared<D3>();msg->header.frame_id=t->image_frame;msg->header.stamp=impl->now();
      auto & box=msg->detections.emplace_back();box.header=msg->header;box.id="restock_marker";
      box.bbox.center.position.x=impl->config_.delivery.distance+dx;box.bbox.center.position.z=.1;
      impl->restock_align(msg);
    };
    for(int i=0;i<9;++i) {
      observe(.03,0);ASSERT_TRUE(t->error.empty())<<t->error;
      EXPECT_NEAR(t->move_x,.03,1e-6);
    }
    observe(.01,.09);EXPECT_NEAR(t->move_yaw,.09,1e-6);
    observe(.019,.079);EXPECT_EQ(t->phase,Phase::RestockObserve);
  }
  void check_shelf_and_return_markers()
  {
    delivery_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    D2::ConstSharedPtr seen;
    const auto topic="/k1muse/perception/qr_depth/requests";
    auto sub=peer->create_subscription<D2>(topic,1,[&](D2::ConstSharedPtr msg){seen=msg;});
    impl->qr_request_pub_=impl->create_publisher<D2>(topic,1);
    ASSERT_TRUE(until([&]{return impl->hardware_ok() && impl->stopped() &&
      impl->qr_request_pub_->get_subscription_count()>0;}));
    SurveyLayer geometry;geometry.left_qr.emplace().marker_id=2;
    TaskManagerNode::RestockLayer layer{};layer.geometry=&geometry;
    auto t=std::make_shared<TaskManagerNode::Active>();
    t->kind=TaskManagerNode::TaskKind::Restock;t->phase=TaskManagerNode::Phase::RestockAlign;
    t->restock=std::make_unique<TaskManagerNode::RestockRun>();t->restock->layer=&layer;
    impl->active_=t;
    const auto frame=[&] {
      const auto ns=impl->now().nanoseconds();
      const Json markers=Json::array({
        {{"id",49},{"corners",{{200,10},{240,10},{240,50},{200,50}}}},
        {{"id",2},{"corners",{{10,20},{30,20},{30,40},{10,40}}}}});
      auto obs=std::make_shared<std_msgs::msg::String>();
      obs->data=Json{{"header",{{"frame_id","camera"},{"stamp",{{"sec",ns/1000000000LL},
        {"nanosec",ns%1000000000LL}}}}},{"image_width",640},{"image_height",360},
        {"markers",markers},{"error",""}}.dump();
      impl->on_cv(obs);return ns;
    };
    const auto shelf_stamp=frame();
    ASSERT_TRUE(until([&]{return bool(seen);}));
    ASSERT_EQ(seen->detections.size(),1u);
    EXPECT_EQ(seen->detections[0].id,"restock_marker");
    EXPECT_DOUBLE_EQ(seen->detections[0].bbox.center.position.x,20);
    EXPECT_EQ(rclcpp::Time(seen->header.stamp).nanoseconds(),shelf_stamp);
    // A full shelf returns via delivery while the restock owner still exists.
    seen.reset();t->phase=TaskManagerNode::Phase::DeliveryAlign;
    t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    t->delivery_run->arm_from_camera.emplace().rotation.w=1;
    const auto platform_stamp=frame();
    ASSERT_TRUE(until([&]{return bool(seen);}));
    ASSERT_EQ(seen->detections.size(),1u);
    EXPECT_EQ(seen->detections[0].id,"LandingPlatform/center");
    EXPECT_DOUBLE_EQ(seen->detections[0].bbox.center.position.x,220);
    EXPECT_EQ(rclcpp::Time(seen->header.stamp).nanoseconds(),platform_stamp);
  }
  void check_placement_command(bool front, size_t source, uint8_t expected)
  {
    delivery_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    std::shared_ptr<const Arm::Goal> received;
    auto server=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [&](const auto &,auto goal) {received=goal;return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    ASSERT_TRUE(until([&]{return impl->hardware_ok() && impl->stopped() &&
      impl->arm_client_->action_server_is_ready();}));
    auto t=std::make_shared<TaskManagerNode::Active>();
    t->id="slot-test";t->phase=front?TaskManagerNode::Phase::RestockPlace:TaskManagerNode::Phase::DeliveryUnload;
    impl->active_=t;
    const Point3 tcp=front?Point3{.41,0,.05}:Point3{.30,0,-.04};
    impl->send_placement("test",source,tcp,front);
    ASSERT_TRUE(until([&]{return bool(received);}));
    EXPECT_EQ(received->command,expected);
    EXPECT_FLOAT_EQ(received->x,tcp[0]);EXPECT_FLOAT_EQ(received->y,tcp[1]);EXPECT_FLOAT_EQ(received->z,tcp[2]);
    EXPECT_FLOAT_EQ(received->expected_lift_z_m,impl->lift_status_->current_z);
  }
  void platform_forward_adjustment()
  {
    delivery_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    ASSERT_TRUE(until([&]{return impl->hardware_ok() && impl->stopped();}));
    auto t=std::make_shared<TaskManagerNode::Active>();
    t->kind=TaskManagerNode::TaskKind::Restock;t->blocked=true;
    t->restock=std::make_unique<TaskManagerNode::RestockRun>();
    impl->active_=t;
    auto & c=impl->config_;
    c.grasp_mode="front";c.front.align_lift=true;c.front.calibrated=true;
    c.front.minimum={.099,-.3,-.105};c.front.maximum={.365,.3,.44};
    c.front.roll=1.57079632679;c.front.pitch=0;c.front.approach_m=.04;
    c.front.poses["ready"]=c.front.poses["carry"]={.24,0,.18,c.front.roll,0};
    c.geometry.camera_xy=std::array<double,2>{.14,0};
    c.position_tolerance=.01;c.approach.max_step=.05;
    impl->restock_config_.min_camera_to_marker=.31;
    t->restock->ox=impl->odom_->pose.pose.position.x+.49;
    auto lift=std::make_shared<LiftStatus>(*impl->lift_status_);
    lift->current_z=.18;impl->lift_status_=lift;
    c.front.preferred_tcp={.355,0,.092};
    impl->adjust_arm_position(ArmGoal::FRONT_PICK_HOLD,{.375,0,-.04},TaskManagerNode::Phase::Grasp);
    ASSERT_EQ(t->adjust.count,1u)<<t->error;
    EXPECT_NEAR(t->adjust.target.forward,.02,1e-6);
    EXPECT_LT(t->adjust.target.lift,.13);
  }
  void delivery_restores_after_correction()
  {
    delivery_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    ASSERT_TRUE(until([&]{return impl->hardware_ok() && impl->stopped();}));
    using Phase=TaskManagerNode::Phase;
    auto t=std::make_shared<TaskManagerNode::Active>();
    t->kind=TaskManagerNode::TaskKind::Delivery;t->phase=Phase::DeliveryUnload;
    t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    impl->active_=t;t->pause_requested=true;
    const auto original_lift=impl->lift_status_;
    const auto original_odom=impl->odom_;
    impl->adjust_arm_position(ArmGoal::TOP_PLACE_FROM_HOLD,{.31,-.02,-.035},Phase::DeliveryUnload);
    ASSERT_EQ(t->phase,Phase::ArmAdjust)<<t->error;
    ASSERT_EQ(t->adjust.count,1u);
    EXPECT_NEAR(t->adjust.target.lateral,-.02,1e-6);
    auto lift=std::make_shared<LiftStatus>(*original_lift);
    lift->current_z+=.005;impl->lift_status_=lift;
    auto odom=std::make_shared<Odom>(*original_odom);
    odom->pose.pose.position.y-=.02;impl->odom_=odom;
    auto & d=*t->delivery_run;
    d.sources={0,1};d.targets[1]={.29,.05,-.045};
    t->phase=Phase::DeliveryUnload;t->pending=TaskManagerNode::Pending::ArmStatus;
    t->hardware_result=true;
    impl->hardware_done();
    ASSERT_EQ(d.index,1u);ASSERT_TRUE(t->adjust.returning);
    EXPECT_NEAR(t->adjust.target.lateral,.02,1e-6);
    EXPECT_DOUBLE_EQ(t->adjust.target.lift,original_lift->current_z);
    impl->odom_=original_odom;impl->lift_status_=original_lift;
    t->adjust.target={0,t->adjust.lift};
    impl->advance_arm_adjust();
    EXPECT_EQ(t->phase,Phase::DeliveryUnload);EXPECT_EQ(t->adjust.count,0u);
    EXPECT_EQ(d.index,1u);
    EXPECT_NEAR(d.targets[1][1],.03,1e-6);EXPECT_NEAR(d.targets[1][2],-.04,1e-6);
  }
  void delivery_coordinate_rejection(bool repeated)
  {
    delivery_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},
      [](auto handle){
        auto result=std::make_shared<Arm::Result>();
        result->result=2;result->reason=7;handle->abort(result);
      });
    ASSERT_TRUE(until([&]{return impl->hardware_ok() && impl->stopped() &&
      impl->arm_client_->action_server_is_ready();}));
    using Phase=TaskManagerNode::Phase;
    auto t=std::make_shared<TaskManagerNode::Active>();
    t->kind=TaskManagerNode::TaskKind::Delivery;t->phase=Phase::DeliveryUnload;
    t->id="delivery-ik";t->arm_retried=repeated;t->inventory_handled=true;
    t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    auto & d=*t->delivery_run;d.sources={0,1,2};d.index=1;
    // Use reachable side targets so a vertical adjustment is possible without moving forward.
    d.targets={Point3{.31,0,-.04},Point3{.29,-.07,-.035},Point3{.29,.07,-.04}};
    impl->active_=t;impl->right_holding_=TaskManagerNode::Holding::Confirmed;
    impl->advance_delivery();
    t->pause_requested=true;  // Inspect the decision before any physical adjustment.
    ASSERT_TRUE(until([&]{return !t->error.empty() ||
      (t->phase==Phase::ArmAdjust && t->pending==TaskManagerNode::Pending::None);}));
    EXPECT_EQ(d.index,1u);EXPECT_EQ(d.delivered,0);
    EXPECT_EQ(impl->right_holding_,TaskManagerNode::Holding::Confirmed);
    if(repeated) {EXPECT_FALSE(t->error.empty());return;}
    ASSERT_TRUE(t->error.empty())<<t->error;
    ASSERT_TRUE(t->arm_retried);EXPECT_NE(t->adjust.target.lift,t->adjust.lift);
    // Simulate a measured 5 mm lift correction and inspect the remaining targets.
    t->adjust.lift-=.005;t->adjust.target={0,t->adjust.lift};
    impl->advance_arm_adjust();
    EXPECT_EQ(t->phase,Phase::DeliveryUnload);
    EXPECT_NEAR(d.targets[0][2],-.04,1e-8);
    EXPECT_NEAR(d.targets[1][2],-.04,1e-8);
    EXPECT_NEAR(d.targets[2][2],-.045,1e-8);
  }
  void delivery_targets_and_settlement(bool correct_yaw=false)
  {
    delivery_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    ASSERT_TRUE(until([&] {return impl->hardware_ok() && impl->stopped();}));
    auto t=std::make_shared<TaskManagerNode::Active>();t->kind=TaskManagerNode::TaskKind::Delivery;
    t->id="delivery-test";t->phase=TaskManagerNode::Phase::DeliveryAlign;t->fetched_quantity=3;
    t->inventory_handled=true;t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    auto & d=*t->delivery_run;d.sources={0,1,2};
    t->fetch_lines.resize(2);t->fetch_lines[0].result.drug_name="酒精";
    t->fetch_lines[1].result.drug_name="感冒灵颗粒";
    impl->cargo_drugs_={"感冒灵颗粒","酒精","酒精"};
    geometry_msgs::msg::Transform transform;transform.translation.x=.11;
    transform.rotation.x=-.5;transform.rotation.y=.5;transform.rotation.z=-.5;transform.rotation.w=.5;
    d.arm_from_camera=transform;
    t->image_frame="camera";t->barrier=impl->now().nanoseconds()-1;
    impl->holding_=impl->right_holding_=impl->left_holding_=TaskManagerNode::Holding::Confirmed;
    impl->active_=t;impl->breakpoints_.insert("before:delivery_hand");
    auto message=std::make_shared<D3>();message->header.stamp=impl->now();message->header.frame_id="camera";
    vision_msgs::msg::Detection3D detection;detection.header=message->header;
    detection.id="LandingPlatform/center";detection.bbox.center.position.z=.5;
    vision_msgs::msg::ObjectHypothesisWithPose hypothesis;hypothesis.hypothesis.class_id="qr_delivery";
    detection.results={hypothesis};message->detections={detection};
    if(correct_yaw) {
      d.target_yaw=.1;
      impl->qr_request_pub_=impl->create_publisher<D2>("/k1muse/perception/qr_depth/requests",rclcpp::QoS(1));
    }
    impl->on_delivery_point(message);
    if(correct_yaw) {
      EXPECT_EQ(t->phase,TaskManagerNode::Phase::DeliveryAlign);
      EXPECT_EQ(d.adjustments,1u);EXPECT_EQ(d.delivered,0);
      EXPECT_NEAR(t->move_yaw,.1,1e-9);
      EXPECT_NEAR(t->move_x,impl->odom_->pose.pose.position.x,1e-9);
      EXPECT_NEAR(t->move_y,impl->odom_->pose.pose.position.y,1e-9);
      return;
    }
    ASSERT_EQ(t->phase,TaskManagerNode::Phase::DeliveryUnload);ASSERT_TRUE(t->pause_requested);
    for(const auto & target:d.targets) {EXPECT_NEAR(target[0],.31,1e-8);EXPECT_NEAR(target[2],-.04,1e-8);}
    EXPECT_NEAR(d.targets[0][1],0,1e-8);EXPECT_NEAR(d.targets[1][1],-.07,1e-8);EXPECT_NEAR(d.targets[2][1],.07,1e-8);
    impl->complete_delivery_item();
    EXPECT_EQ(d.delivered,1);EXPECT_EQ(d.index,0u);EXPECT_EQ(t->fetched_quantity,3);
    EXPECT_TRUE(t->inventory_handled);EXPECT_EQ(impl->holding_,TaskManagerNode::Holding::Empty);
    EXPECT_EQ(impl->right_holding_,TaskManagerNode::Holding::Confirmed);
    // A later idle/return error cannot undo an already successful delivery.
    t->error="idle feedback timeout";EXPECT_EQ(d.delivered,1);EXPECT_STREQ(impl->delivery_status(*t),"failed");
    d.index=1;impl->complete_delivery_item();d.index=2;impl->complete_delivery_item();
    EXPECT_EQ(t->fetched_quantity,3);EXPECT_EQ(d.delivered,3);EXPECT_STREQ(impl->delivery_status(*t),"complete");
    EXPECT_EQ(t->fetch_lines[0].result.delivered_quantity,2);
    EXPECT_EQ(t->fetch_lines[1].result.delivered_quantity,1);
    EXPECT_TRUE(std::all_of(impl->cargo_drugs_.begin(),impl->cargo_drugs_.end(),[](const auto & name){return name.empty();}));
    EXPECT_EQ(impl->left_holding_,TaskManagerNode::Holding::Empty);
    impl->finish_fetch();EXPECT_FALSE(impl->active_);
    EXPECT_EQ(impl->last_result_["delivered_quantity"],3);EXPECT_EQ(impl->last_result_["status"],"failed");
  }
  void delivery_retreat_target(bool configured)
  {
    delivery_config();
    if(configured) {cfg["delivery"]["retreat_distance_m"]=.30;}
    else {cfg["delivery"].remove("retreat_distance_m");}
    save_config();start();auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    ASSERT_TRUE(until([&] {return impl->hardware_ok() && impl->stopped() && impl->gate_->service_is_ready();}));
    const double distance=configured?.30:.15;
    EXPECT_DOUBLE_EQ(impl->config_.delivery.retreat_distance,distance);
    auto odom=std::make_shared<Odom>(*impl->odom_);
    odom->pose.pose.position.x=1.2;odom->pose.pose.position.y=-.4;
    odom->pose.pose.orientation.z=std::sin(M_PI/4);odom->pose.pose.orientation.w=std::cos(M_PI/4);
    impl->odom_=odom;
    auto t=std::make_shared<TaskManagerNode::Active>();t->kind=TaskManagerNode::TaskKind::Delivery;
    t->id="delivery-retreat";t->phase=TaskManagerNode::Phase::DeliveryReady;
    t->pending=TaskManagerNode::Pending::ArmStatus;t->hardware_result=true;
    t->pause_requested=true;t->step_started=Clock::now();
    t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    auto & d=*t->delivery_run;d.sources={0};d.index=1;d.delivered=1;d.target_yaw=-.7;
    impl->active_=t;impl->motion_inhibited_=true;
    impl->hardware_done();
    ASSERT_EQ(t->phase,TaskManagerNode::Phase::DeliveryWithdraw);
    EXPECT_FALSE(impl->motion_inhibited_);EXPECT_FALSE(t->local_open);EXPECT_FALSE(navigation);
    EXPECT_NEAR(d.withdraw_x,1.2,1e-9);EXPECT_NEAR(d.withdraw_y,-.4-distance,1e-9);
    EXPECT_NEAR(d.withdraw_yaw,M_PI/2,1e-9);
    // Simulate partial progress while paused: resume keeps the original target.
    odom->pose.pose.position.y-=.05;odom->header.stamp=impl->now();t->pause_requested=false;
    impl->advance_delivery();
    EXPECT_NEAR(t->move_x,1.2,1e-9);EXPECT_NEAR(t->move_y,-.4-distance,1e-9);
    EXPECT_NEAR(t->move_yaw,M_PI/2,1e-9);
    EXPECT_EQ(t->next_phase,TaskManagerNode::Phase::DeliveryWithdraw);
    EXPECT_FALSE(navigation);
  }
  void delivery_waits_for_one_local_stop()
  {
    gate.reset();
    unsigned stop_requests=0;
    int64_t confirmed_stamp=0;
    gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [&](Control::Request::SharedPtr req,Control::Response::SharedPtr res) {
        if(req->operation=="wait_stopped") {
          ++stop_requests;
          confirmed_stamp=peer->now().nanoseconds();
          res->result=Json{{"stopped",true},{"odom_stamp_ns",confirmed_stamp}}.dump();
        }
        res->accepted=true;
      });
    delivery_config();save_config();start();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    ASSERT_TRUE(until([&] {return impl->hardware_ok() && impl->stopped() && impl->gate_->service_is_ready();}));
    auto t=std::make_shared<TaskManagerNode::Active>();
    t->id="delivery-local-stop";t->kind=TaskManagerNode::TaskKind::Delivery;
    t->phase=t->next_phase=TaskManagerNode::Phase::DeliveryAlign;
    t->local_open=true;t->pending=TaskManagerNode::Pending::Local;
    t->cv_maybe=true;t->depth_mode="marker";
    t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    t->delivery_run->budget_active=true;t->budget_tick=Clock::now();
    impl->active_=t;
    timer->cancel();
    impl->stop_local();
    ASSERT_TRUE(until([&] {return impl->stop_feedback_.has_value();}));
    EXPECT_EQ(t->barrier,0);
    auto moving=std::make_shared<Odom>(*impl->odom_);
    moving->header.stamp=rclcpp::Time(confirmed_stamp);
    moving->twist.twist.linear.x=.03;
    impl->on_odom(moving);
    EXPECT_EQ(t->barrier,0);
    auto stopped=std::make_shared<Odom>(*moving);
    stopped->header.stamp=peer->now();stopped->twist.twist.linear.x=0.;
    impl->on_odom(stopped);
    EXPECT_EQ(t->barrier,0);
    auto moving_chassis=std::make_shared<ChassisStatus>();
    moving_chassis->header.stamp=peer->now();moving_chassis->state=1U;
    impl->chassis_status_=moving_chassis;impl->finish_stop_feedback();
    EXPECT_EQ(t->barrier,0);
    auto idle_chassis=std::make_shared<ChassisStatus>(*moving_chassis);
    idle_chassis->header.stamp=peer->now();idle_chassis->state=0U;
    impl->chassis_status_=idle_chassis;impl->finish_stop_feedback();
    ASSERT_TRUE(until([&] {return t->barrier>0 && t->pending==TaskManagerNode::Pending::None;}));
    EXPECT_EQ(stop_requests,1u);
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::DeliveryAlign);
    EXPECT_FALSE(t->local_open);
    EXPECT_FALSE(navigation);
  }
  void delivery_budget_is_not_a_fetch_budget()
  {
    start();auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    auto t=std::make_shared<TaskManagerNode::Active>();t->kind=TaskManagerNode::TaskKind::Delivery;
    t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();
    t->delivery_run->budget_active=true;t->delivery_run->elapsed=1;t->framing_elapsed=99;
    t->budget_tick=Clock::now()-std::chrono::milliseconds(100);impl->active_=t;
    impl->enter(TaskManagerNode::Phase::DeliveryAlign,"align");
    EXPECT_GT(t->delivery_run->elapsed,1.09);EXPECT_DOUBLE_EQ(t->framing_elapsed,99);
    const double elapsed=t->delivery_run->elapsed;t->pause_requested=true;
    t->budget_tick=Clock::now()-std::chrono::seconds(1);impl->update_budgets();
    EXPECT_DOUBLE_EQ(t->delivery_run->elapsed,elapsed);impl->active_.reset();
  }
  std::string dir; YAML::Node cfg; Json document;
  void wake_feedback_handoff(bool unknown_result)
  {
    start();prepare(tasks());confirm_empty();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    using Handle=rclcpp_action::ServerGoalHandle<Arm>;
    std::vector<std::shared_ptr<Handle>> goals;
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto) {return rclcpp_action::CancelResponse::REJECT;},
      [&](auto handle) {goals.push_back(handle);if(handle->get_goal()->command==ArmGoal::MOVE_POSE) {auto r=std::make_shared<Arm::Result>();r->result=3;handle->succeed(r);}});
    auto lift=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto) {return rclcpp_action::GoalResponse::REJECT;},
      [](auto) {return rclcpp_action::CancelResponse::REJECT;},[](auto) {});
    ASSERT_TRUE(until([&] {return impl->arm_client_->action_server_is_ready() &&
      impl->lift_client_->action_server_is_ready() && impl->hardware_ok();}));
    impl->config_.wake_feedback.enabled=true;
    impl->holding_=TaskManagerNode::Holding::Confirmed;
    impl->start_gripper_feedback();EXPECT_EQ(impl->wake_step_,TaskManagerNode::WakeStep::None);
    impl->holding_=TaskManagerNode::Holding::Empty;
    impl->right_holding_=TaskManagerNode::Holding::Unknown;
    impl->start_gripper_feedback();EXPECT_EQ(impl->wake_step_,TaskManagerNode::WakeStep::None);
    impl->right_holding_=TaskManagerNode::Holding::Empty;
    impl->start_gripper_feedback();
    ASSERT_TRUE(until([&] {return goals.size()==1;}));
    EXPECT_EQ(goals[0]->get_goal()->command,ArmGoal::GRIPPER);
    EXPECT_FLOAT_EQ(goals[0]->get_goal()->target_rad,.5f);
    auto busy=std::make_shared<ArmStatus>(*impl->arm_status_);busy->is_busy=true;
    busy->header.stamp=manager->now();impl->arm_status_=busy;
    EXPECT_FALSE(impl->hardware_ok());EXPECT_TRUE(impl->hardware_ready_for_task());
    const auto * selected=impl->warehouse_.select("酒精",!impl->config_.no_qr,impl->config_.grasp_mode);
    EXPECT_EQ(impl->fetch_admission_error(selected),"");
    Fetch::Goal request;request.items.emplace_back();request.items[0].quantity=1;request.items[0].drug_name="酒精";
    auto response=fetch->async_send_goal(request);
    ASSERT_TRUE(until([&] {return response.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
    ASSERT_TRUE(response.get());ASSERT_TRUE(impl->active_);
    EXPECT_EQ(impl->active_->phase,TaskManagerNode::Phase::Prepare);
    EXPECT_EQ(impl->active_->pending,TaskManagerNode::Pending::None);EXPECT_FALSE(navigation);
    auto result=std::make_shared<Arm::Result>();
    if(unknown_result) {
      goals[0]->abort(result);
      ASSERT_TRUE(until([&] {return !impl->wake_error_.empty();}));
      EXPECT_EQ(impl->wake_step_,TaskManagerNode::WakeStep::Open);
      impl->check_gripper_feedback();
      EXPECT_EQ(impl->active_->phase,TaskManagerNode::Phase::Prepare);
      EXPECT_EQ(goals.size(),1u);EXPECT_FALSE(navigation);return;
    }
    result->result=3;goals[0]->succeed(result);
    ASSERT_TRUE(until([&] {return goals.size()==2;}));
    EXPECT_EQ(goals[1]->get_goal()->command,ArmGoal::GRIPPER);
    EXPECT_FLOAT_EQ(goals[1]->get_goal()->target_rad,0.0f);
    EXPECT_EQ(impl->active_->phase,TaskManagerNode::Phase::Prepare);EXPECT_FALSE(navigation);
    goals[1]->succeed(std::make_shared<Arm::Result>(*result));
    ASSERT_TRUE(until([&] {return navigation!=nullptr;}));
    EXPECT_EQ(impl->wake_step_,TaskManagerNode::WakeStep::None);
    EXPECT_EQ(goals.size(),3u);
  }
  void parallel_ready(bool lifecycle_first, bool lifecycle_failure=false)
  {
    start();prepare(tasks());confirm_empty();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    using Handle=rclcpp_action::ServerGoalHandle<Arm>;
    std::vector<std::shared_ptr<Handle>> arms;
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[&](auto h){arms.push_back(h);});
    auto lift=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    std::shared_ptr<rmw_request_id_t> resume;std::string resume_id;
    gate.reset();gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [&](std::shared_ptr<rmw_request_id_t> header,Control::Request::SharedPtr req){
        if(req->operation=="set_navigation_compute" && Json::parse(req->arguments)["state"]=="active") {
          resume=header;resume_id=req->request_id;return;
        }
        Control::Response r;r.accepted=true;r.result=Json{{"stopped",true},{"odom_stamp_ns",peer->now().nanoseconds()}}.dump();gate->send_response(*header,r);
      });
    ASSERT_TRUE(until([&]{return impl->arm_client_->action_server_is_ready() &&
      impl->lift_client_->action_server_is_ready() && impl->gate_->service_is_ready() && impl->hardware_ok();}));
    Fetch::Goal goal;goal.items.emplace_back();goal.items[0].drug_name="酒精";goal.items[0].quantity=1;
    const auto sent=fetch->async_send_goal(goal);
    ASSERT_TRUE(until([&]{return arms.size()==1 && bool(resume) &&
      sent.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
    ASSERT_TRUE(sent.get());
    ASSERT_TRUE(impl->active_);EXPECT_EQ(arms[0]->get_goal()->command,ArmGoal::MOVE_POSE);
    EXPECT_EQ(impl->active_->pending,TaskManagerNode::Pending::Arm);EXPECT_FALSE(navigation);
    const auto acknowledge=[&] {
      Control::Response r;r.accepted=!lifecycle_failure;r.operation_id=resume_id;
      r.error=lifecycle_failure?"resume failed":"";r.result="{}";gate->send_response(*resume,r);
    };
    if(lifecycle_first) {
      acknowledge();ASSERT_TRUE(until([&]{return impl->gate_state_.empty();}));
      ASSERT_TRUE(impl->active_);EXPECT_EQ(impl->active_->pending,TaskManagerNode::Pending::Arm);
      EXPECT_FALSE(navigation);
    }
    auto result=std::make_shared<Arm::Result>();result->result=3;arms[0]->succeed(result);
    if(!lifecycle_first) {
      ASSERT_TRUE(until([&]{return impl->active_->arm_prepared;}));EXPECT_FALSE(navigation);acknowledge();
    }
    if(lifecycle_failure) {ASSERT_TRUE(until([&]{return !impl->active_;}));EXPECT_FALSE(navigation);}
    else {ASSERT_TRUE(until([&]{return bool(navigation);}));}
    EXPECT_EQ(arms.size(),1u);  // First leg reuses the prewarmed lifecycle result.
  }
  void operator_recovery(bool lower,bool fault=false,bool late_service=false)
  {
    arm_fault=fault;start();prepare(tasks());auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    std::shared_ptr<rmw_request_id_t> stop_header;
    rclcpp::Service<Trigger>::SharedPtr stop_service;
    stop_service=peer->create_service<Trigger>("/k1muse/arm/stop",
      [&](std::shared_ptr<rmw_request_id_t> header,Trigger::Request::SharedPtr) {stop_header=header;});
    std::vector<uint8_t> commands;
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[&](auto handle) {
        commands.push_back(handle->get_goal()->command);
        if(handle->get_goal()->command==ArmGoal::HOME) {arm_fault=false;}
        auto result=std::make_shared<Arm::Result>();result->result=3;handle->succeed(result);
      });
    ASSERT_TRUE(until([&]{return impl->arm_stop_client_->service_is_ready() && impl->arm_client_->action_server_is_ready() && impl->arm_status_ && impl->lift_status_ && impl->stopped();}));
    impl->holding_=impl->left_holding_=impl->right_holding_=TaskManagerNode::Holding::Confirmed;
    impl->cargo_drugs_={"酒精","酒精","感冒灵颗粒"};impl->motion_inhibited_=true;
    std::shared_ptr<rmw_request_id_t> motion_reply;bool continued=false;
    if(late_service) {
      gate.reset();gate=peer->create_service<Control>("/k1muse/web/navigation/control",
        [&](std::shared_ptr<rmw_request_id_t> header,Control::Request::SharedPtr req) {
          if(req->operation=="set_motion") {motion_reply=header;return;}
          Control::Response response;response.accepted=true;response.result="{}";
          gate->send_response(*header,response);
        });
      ASSERT_TRUE(until([&]{return impl->gate_->service_is_ready();}));
      auto old=std::make_shared<TaskManagerNode::Active>();old->kind=TaskManagerNode::TaskKind::Delivery;
      old->id="old-motion";old->context=impl->context_;impl->active_=old;
      impl->web_call("set_motion",Json::object(),[&]{continued=true;});
      ASSERT_TRUE(until([&]{return bool(motion_reply);}));
    }
    auto request=std::make_shared<Control::Request>();request->request_id="operator-reset";
    request->operation=lower?"recover_lower":"recover_upper";request->arguments="{}";
    auto reply=control->async_send_request(request);
    ASSERT_TRUE(until([&]{return reply.wait_for(std::chrono::seconds(0))==std::future_status::ready && bool(stop_header);}));
    ASSERT_TRUE(reply.get()->accepted);EXPECT_TRUE(impl->recovery_pending_);
    EXPECT_EQ(impl->holding_,TaskManagerNode::Holding::Confirmed);EXPECT_TRUE(commands.empty());
    Trigger::Response stopped;stopped.success=true;stop_service->send_response(*stop_header,stopped);
    if(late_service) {
      ASSERT_TRUE(until([&]{return impl->operator_recovery_->step==1;}));
      EXPECT_FALSE(continued);EXPECT_TRUE(impl->active_);
      Control::Response rejected;rejected.error="operator recovery owns motion";
      gate->send_response(*motion_reply,rejected);
    }
    ASSERT_TRUE(until([&]{return !impl->operator_recovery_;}));
    EXPECT_EQ(impl->operator_recovery_result_["status"],"succeeded");
    EXPECT_FALSE(impl->motion_inhibited_);EXPECT_FALSE(impl->recovery_pending_);EXPECT_FALSE(navigation);
    EXPECT_TRUE(impl->inference_->idle());EXPECT_TRUE(impl->ready_);
    EXPECT_FALSE(continued);EXPECT_FALSE(impl->active_);
    EXPECT_EQ(impl->holding_,TaskManagerNode::Holding::Empty);
    if(lower) {
      EXPECT_EQ(commands,fault?(std::vector<uint8_t>{ArmGoal::HOME,ArmGoal::GRIPPER}):(std::vector<uint8_t>{ArmGoal::GRIPPER,ArmGoal::HOME}));
      EXPECT_EQ(impl->left_holding_,TaskManagerNode::Holding::Confirmed);
    } else {
      EXPECT_TRUE(commands.empty());EXPECT_EQ(impl->cargo_drugs_,(std::array<std::string,3>{}));
      EXPECT_EQ(impl->left_holding_,TaskManagerNode::Holding::Empty);
      EXPECT_EQ(impl->right_holding_,TaskManagerNode::Holding::Empty);
    }
  }
  void parallel_transport(bool lifecycle_first)
  {
    start();prepare(tasks());confirm_empty();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    using Handle=rclcpp_action::ServerGoalHandle<Arm>;
    std::vector<std::shared_ptr<Handle>> arms;
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[&](auto h){arms.push_back(h);});
    unsigned resumes=0;std::shared_ptr<rmw_request_id_t> resume;
    gate.reset();gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [&](std::shared_ptr<rmw_request_id_t> header,Control::Request::SharedPtr req) {
        if(req->operation=="set_navigation_compute" && Json::parse(req->arguments)["state"]=="active") {
          ++resumes;resume=header;return;
        }
        Control::Response r;r.accepted=true;r.result=Json{{"stopped",true},{"odom_stamp_ns",peer->now().nanoseconds()}}.dump();gate->send_response(*header,r);
      });
    ASSERT_TRUE(until([&]{return impl->arm_client_->action_server_is_ready() &&
      impl->gate_->service_is_ready() && impl->hardware_ok() && impl->stopped();}));
    // Isolate the shared posture handoff with the standalone business owner.
    auto t=std::make_shared<TaskManagerNode::Active>();t->kind=TaskManagerNode::TaskKind::Delivery;
    t->id="transport-handoff";t->context=impl->context_;t->business_reserved=true;t->leg=1;
    t->delivery_run=std::make_unique<TaskManagerNode::DeliveryRun>();t->pause_requested=true;
    impl->active_=t;impl->holding_=TaskManagerNode::Holding::Confirmed;
    EXPECT_FALSE(impl->prepare_business_arm(true));
    ASSERT_TRUE(until([&]{return arms.size()==1 && bool(resume);}));
    const auto request=arms[0]->get_goal();
    EXPECT_EQ(request->command,ArmGoal::MOVE_POSE);
    const auto & target=impl->profile().poses.at("transport");
    EXPECT_FLOAT_EQ(request->x,target[0]);EXPECT_FLOAT_EQ(request->pitch,target[4]);
    EXPECT_FALSE(navigation);
    const auto acknowledge=[&] {Control::Response r;r.accepted=true;r.result="{}";gate->send_response(*resume,r);};
    if(lifecycle_first) {
      acknowledge();ASSERT_TRUE(until([&]{return impl->gate_state_.empty();}));
      EXPECT_FALSE(t->transport_prepared);EXPECT_FALSE(navigation);
    }
    auto result=std::make_shared<Arm::Result>();result->result=3;arms[0]->succeed(result);
    ASSERT_TRUE(until([&]{return t->transport_prepared;}));
    EXPECT_EQ(impl->holding_,TaskManagerNode::Holding::Confirmed);
    EXPECT_FALSE(t->standby_done);EXPECT_FALSE(impl->motion_inhibited_);EXPECT_FALSE(navigation);
    if(!lifecycle_first) {acknowledge();ASSERT_TRUE(until([&]{return impl->gate_state_.empty();}));}
    EXPECT_TRUE(impl->prepare_business_arm(true));EXPECT_EQ(arms.size(),1u);
    t->pause_requested=false;Pose pose;pose.header.frame_id="map";pose.pose.orientation.w=1;
    impl->begin_navigation(pose,TaskManagerNode::Phase::Finish);
    ASSERT_TRUE(until([&]{return bool(navigation);}));EXPECT_EQ(resumes,1u);
  }
  void standby_parallel()
  {
    start();prepare(tasks());confirm_empty();
    auto impl=std::static_pointer_cast<TaskManagerNode>(manager);
    std::shared_ptr<rclcpp_action::ServerGoalHandle<Arm>> home;
    auto arm=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[&](auto h){home=h;});
    std::shared_ptr<rmw_request_id_t> park;
    gate.reset();gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [&](std::shared_ptr<rmw_request_id_t> header,Control::Request::SharedPtr req){
        EXPECT_EQ(req->operation,"set_navigation_compute");
        EXPECT_EQ(Json::parse(req->arguments)["state"],"parked");park=header;
      });
    ASSERT_TRUE(until([&]{return impl->arm_client_->action_server_is_ready() && impl->hardware_ok();}));
    auto t=std::make_shared<TaskManagerNode::Active>();t->is_fetch=true;t->kind=TaskManagerNode::TaskKind::Fetch;
    t->phase=TaskManagerNode::Phase::Finish;t->business_reserved=true;t->id="standby";t->context=impl->context_;impl->active_=t;
    impl->holding_=TaskManagerNode::Holding::Confirmed;
    EXPECT_TRUE(impl->return_standby(true));EXPECT_FALSE(home);
    impl->holding_=TaskManagerNode::Holding::Empty;
    EXPECT_TRUE(impl->return_standby(false));EXPECT_FALSE(home);
    EXPECT_FALSE(impl->return_standby(true));
    ASSERT_TRUE(until([&]{return bool(home) && bool(park);}));EXPECT_EQ(home->get_goal()->command,ArmGoal::HOME);
    Control::Response response;response.accepted=true;response.result="{}";gate->send_response(*park,response);
    ASSERT_TRUE(until([&]{return t->resources_parked;}));EXPECT_EQ(t->pending,TaskManagerNode::Pending::Arm);
    auto result=std::make_shared<Arm::Result>();result->result=3;home->succeed(result);
    ASSERT_TRUE(until([&]{return t->standby_done;}));EXPECT_EQ(t->pending,TaskManagerNode::Pending::None);
    EXPECT_FALSE(impl->motion_inhibited_);EXPECT_EQ(impl->active_,t);
  }
  rclcpp::Node::SharedPtr peer, manager; rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Client<Control>::SharedPtr control, nav_control;
  rclcpp_action::Client<Fetch>::SharedPtr fetch; rclcpp_action::Client<Task>::SharedPtr navigate;
  rclcpp::Service<Control>::SharedPtr gate; rclcpp_action::Server<Nav>::SharedPtr nav_server;
  std::shared_ptr<rclcpp_action::ServerGoalHandle<Nav>> navigation;
  rclcpp::Publisher<ArmStatus>::SharedPtr arm_pub; rclcpp::Publisher<ChassisStatus>::SharedPtr chassis_pub;
  rclcpp::Publisher<LiftStatus>::SharedPtr lift_pub;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub; rclcpp::TimerBase::SharedPtr timer;
  unsigned context_sequence{0};
  bool lift_fault{false},arm_fault{false};
};

TEST_F(FetchStartupTest, PrescriptionKeepsOriginalTaskAndRealDeliveryAcrossRestart)
{
  prescription_round_trip();
}

TEST_F(FetchStartupTest, RestockUsesSyncedWarehouseGeometry)
{restock_uses_synced_warehouse_geometry();}

TEST_F(FetchStartupTest, QuantityPlanUsesRequestAndContinuesPastPhysicalShortage)
{quantity_admission();}

TEST_F(FetchStartupTest, WakeGripperAdmitsFastFetchAndWaitsForCloseBeforeNavigation)
{wake_feedback_handoff(false);}

TEST_F(FetchStartupTest, UnknownWakeGripperResultDoesNotReplayOrReleaseHardware)
{wake_feedback_handoff(true);}

TEST_F(FetchStartupTest, FetchWithoutAcceptedCallbackDoesNotOccupyManager)
{
  uncommitted_admission(true);
}
TEST_F(FetchStartupTest, CurrentAdmissionSharesRealConditionsAndKeepsCapabilitySeparate)
{
  current_admission();
}

TEST_F(FetchStartupTest, NavigationWithoutAcceptedCallbackDoesNotOccupyManager)
{
  uncommitted_admission(false);
}

TEST_F(FetchStartupTest, RejectedAdmissionKeepsItsFeedbackAfterHardwareRecovers)
{
  start();prepare(tasks());confirm_empty();lift_fault=true;
  ASSERT_TRUE(until([this]{return inspect()["feedback"]["lift"]["fault"].get<bool>();}));
  Fetch::Goal goal;goal.items.emplace_back();goal.items[0].quantity=1;goal.items[0].drug_name="酒精";auto future=fetch->async_send_goal(goal);
  ASSERT_TRUE(until([&]{return future.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
  EXPECT_FALSE(future.get());
  const auto rejection=inspect()["last_fetch_rejection"];
  ASSERT_EQ(rejection.at("items").size(),1u);
  EXPECT_EQ(rejection.at("items").at(0).at("drug"),"酒精");EXPECT_FALSE(rejection["goal_id"].get<std::string>().empty());
  EXPECT_EQ(rejection["reason"],"hardware_not_ready_or_stale");
  EXPECT_EQ(rejection["holding"],"empty");EXPECT_FALSE(rejection["busy"].get<bool>());
  EXPECT_TRUE(rejection["feedback"]["lift"]["fault"].get<bool>());
  EXPECT_FALSE(rejection["feedback"]["hardware_ok"].get<bool>());
  lift_fault=false;
  ASSERT_TRUE(until([this]{return inspect()["feedback"]["hardware_ok"].get<bool>();}));
  EXPECT_EQ(inspect()["last_fetch_rejection"],rejection);EXPECT_FALSE(inspect()["busy"].get<bool>());
}

TEST_F(FetchStartupTest, LoadsOnceAndOnlyRestartSeesDiskChanges)
{
  start(); const auto first = inspect();
  EXPECT_EQ(first["warehouse"]["loaded_revision"], 1);
  EXPECT_EQ(first["holding"], "unknown");
  const auto preview = Json::parse(call("preview").result);
  ASSERT_EQ(preview["warehouse_targets"].size(), 3u);
  EXPECT_NEAR(preview["warehouse_targets"][0]["initial_lift_z_m"].get<double>(), .078, 1e-12);
  document["revision"] = 2; save_document();
  prepare(tasks()); confirm_empty(); EXPECT_TRUE(call("reload").accepted);
  EXPECT_EQ(inspect()["warehouse"]["loaded_revision"], 1);
  stop(); start();
  EXPECT_EQ(inspect()["warehouse"]["loaded_revision"], 2);
  EXPECT_NE(inspect()["manager_instance"], first["manager_instance"]);
  EXPECT_EQ(inspect()["holding"], "unknown");
}

TEST_F(FetchStartupTest, NoQrDefaultsOffAndIsReportedWhenExplicitlyEnabled)
{
  cfg["qr"].remove("no_qr");save_config();start();
  EXPECT_FALSE(inspect()["no_qr"].get<bool>());
  EXPECT_FALSE(inspect()["warehouse"]["capabilities"]["qr"]["no_qr"].get<bool>());
  stop();cfg["qr"]["no_qr"]=true;save_config();start();
  EXPECT_TRUE(inspect()["no_qr"].get<bool>());
  EXPECT_TRUE(inspect()["warehouse"]["capabilities"]["qr"]["no_qr"].get<bool>());
}

TEST_F(FetchStartupTest, DepthApproachIsOptInAndRequiresRestartForChanges)
{
  cfg.remove("approach");save_config();start();
  EXPECT_FALSE(inspect()["warehouse"]["capabilities"]["approach"]["enabled"].get<bool>());
  stop();cfg["approach"]["enabled"]=true;save_config();start();confirm_empty();
  EXPECT_TRUE(inspect()["warehouse"]["capabilities"]["approach"]["enabled"].get<bool>());
  cfg["approach"]["target_distance_m"]=.24;save_config();
  EXPECT_EQ(call("reload").error,"restart_required");
}

TEST_F(FetchStartupTest, LatestBestEffortOdometrySupportsStoppedFeedback)
{
  latest_best_effort_odom();
}

TEST_F(FetchStartupTest, ReloadUpdatesOnlyMechanicalProfilesAndDoesNotPartiallyApply)
{
  start(); EXPECT_FALSE(call("reload").accepted); confirm_empty();
  YAML::Node steps(YAML::NodeType::Sequence);
  const auto original = cfg["grasp"]["front"]["pick"];
  for (std::size_t i = 0; i < original.size(); ++i) {
    if (i + 1 == original.size()) {steps.push_back(YAML::Load("{id: extra_debug_pose, type: pose, target: contact}"));}
    steps.push_back(original[i]);
  }
  cfg["grasp"]["front"]["pick"] = steps;
  save_config(); ASSERT_TRUE(call("reload").accepted);
  EXPECT_EQ(Json::parse(call("preview").result)["pick"].size(), 6u);
  const auto good = YAML::Dump(cfg);
  for (const auto path : {"geometry", "navigation", "qr_mode", "framing", "motion", "limits", "return", "calibration"}) {
    SCOPED_TRACE(path); cfg = YAML::Load(good);
    const std::string key(path);
    if (key == "geometry") cfg["geometry"]["lift_zero_height_m"] = .223;
    if (key == "navigation") cfg["navigation"]["observation_distance_m"] = .31;
    if (key == "qr_mode") cfg["qr"]["no_qr"] = true;
    if (key == "framing") cfg["framing"]["target_u_ratio"] = .61;
    if (key == "motion") cfg["search"]["speed_mps"] = .05;
    if (key == "limits") cfg["limits"]["local_timeout_sec"] = 12.;
    if (key == "return") cfg["route"]["return_point"] = "other";
    if (key == "calibration") cfg["grasp"]["front"]["calibration_confirmed"] = false;
    cfg["grasp"]["front"]["pick"][0]["id"] = "must_not_apply";
    save_config(); const auto response = call("reload");
    EXPECT_FALSE(response.accepted); EXPECT_EQ(response.error, "restart_required");
    EXPECT_EQ(Json::parse(call("preview").result)["pick"].size(), 6u);
    EXPECT_EQ(Json::parse(call("preview").result)["pick"][0]["id"], "front_ready");
  }
  EXPECT_EQ(inspect()["warehouse"]["loaded_revision"], 1);
  try {manager->set_parameter(rclcpp::Parameter("warehouse_config_file", dir + "/other.json"));}
  catch (const std::exception &) {}
  EXPECT_EQ(manager->get_parameter("warehouse_config_file").as_string(), dir + "/warehouse.json");
}

TEST_F(FetchStartupTest, LegacyFixedHeightFieldsCannotLowerSearchPlatform)
{
  cfg["grasp"]["front"]["observation_drop_m"] = .05;
  cfg["grasp"]["front"]["preferred_tcp_z"] = .10;
  cfg["grasp"]["front"]["height_tolerance"] = .01;
  save_config();const auto loaded=load_fetch_config(dir+"/fetch.yaml");
  ASSERT_TRUE(loaded.front_observation_drop);
  EXPECT_DOUBLE_EQ(*loaded.front_observation_drop,0);
  EXPECT_NEAR(warehouse_initial_lift(.30,*loaded.front_observation_drop,.222),.078,1e-9);
  EXPECT_NEAR(warehouse_initial_lift(.60,*loaded.front_observation_drop,.222),.378,1e-9);
  EXPECT_TRUE(loaded.front.align_lift);
  EXPECT_EQ(loaded.front.preferred_tcp,(Point3{.358,0,.092}));
}

TEST_F(FetchStartupTest, YamlModeOverridesStoredLayerGraspWithoutChangingWarehouseRevision)
{
  cfg["grasp"]["mode"]="top";
  cfg["grasp"].remove("front"); // An unused profile is not a startup dependency.
  save_config();start();
  const auto state=inspect();
  EXPECT_EQ(state["warehouse"]["loaded_revision"],document["revision"]);
  EXPECT_EQ(document["layout"]["shelves"][0]["levels"][0]["fetch"]["grasp"],"front");
  const auto preview=Json::parse(call("preview",{{"drug_name","酒精"},{"quantity",3}}).result);
  EXPECT_EQ(preview["grasp"],"top");
  EXPECT_EQ(preview["selected_target_available"],true);
  EXPECT_EQ(preview["placement"][0]["command"],ArmGoal::TOP_PICK_PLACE_LEFT);
  EXPECT_EQ(preview["placement"][2]["command"],ArmGoal::TOP_PICK_HOLD);
}

TEST_F(FetchStartupTest, GraspModeChangeRequiresRestartAndRejectsInvalidMode)
{
  save_config();auto current=load_fetch_config(dir+"/fetch.yaml");
  cfg["grasp"]["mode"]="top";save_config();
  const auto candidate=load_fetch_config(dir+"/fetch.yaml");
  EXPECT_THROW(reload_fetch_profiles(current,candidate),std::runtime_error);
  cfg["grasp"]["mode"]="automatic";save_config();
  EXPECT_THROW(load_fetch_config(dir+"/fetch.yaml"),std::runtime_error);
}

TEST_F(FetchStartupTest, InvalidSequenceFailsAtLoadAndKeepsCommonSurveyGeometry)
{
  cfg["grasp"]["front"]["pick"][4]["type"]="open";
  save_config();
  EXPECT_THROW(load_fetch_config(dir+"/fetch.yaml"),std::runtime_error);
  std::string error;
  const auto shared=load_fetch_config(dir+"/fetch.yaml",&error);
  EXPECT_FALSE(error.empty());EXPECT_TRUE(shared.front.pick.empty());
  EXPECT_NEAR(*shared.geometry.lift_zero_height_m,.222,1e-9);
  EXPECT_EQ(shared.front.poses.at("ready")[0],.1);
  start();
  EXPECT_FALSE(inspect()["warehouse"]["fetch_config_error"].get<std::string>().empty());
}

TEST_F(FetchStartupTest, MissingTopWorkingPointDoesNotUseAnInstallationDefault)
{
  cfg["grasp"]["mode"]="top";cfg["grasp"]["top"].remove("preferred_tcp_xyz");save_config();
  EXPECT_THROW(load_fetch_config(dir+"/fetch.yaml"),std::runtime_error);
  std::string error;const auto shared=load_fetch_config(dir+"/fetch.yaml",&error);
  EXPECT_FALSE(error.empty());EXPECT_EQ(shared.top.poses.at("ready")[0],.1);
}

TEST_F(FetchStartupTest, PreviewAlwaysUsesTheLoadedYamlMode)
{
  start();
  const auto preview=Json::parse(call("preview",{{"grasp","top"}}).result);
  EXPECT_EQ(preview["grasp"],"front");EXPECT_FALSE(preview["pick"].empty());
}

TEST_F(FetchStartupTest, InvalidWarehouseKeepsOrdinaryNavigationUsable)
{
  {std::ofstream file(dir + "/warehouse.json"); file << "{invalid";}
  start(); EXPECT_NE(inspect()["warehouse"]["load_error"], ""); prepare(tasks());
  Task::Goal goal; goal.task_name = "origin";
  auto sent = navigate->async_send_goal(goal);
  ASSERT_TRUE(until([&] {return sent.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}));
  ASSERT_TRUE(sent.get());
  auto result = navigate->async_get_result(sent.get());
  ASSERT_TRUE(until([this] {return bool(navigation);}));
  navigation->succeed(std::make_shared<Nav::Result>());
  ASSERT_TRUE(until([&] {return result.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}));
  EXPECT_EQ(result.get().code, Code::SUCCEEDED);
}

TEST_F(FetchStartupTest, ContextChangesAreCheckedWithoutReloadingWarehouse)
{
  start(); prepare(tasks()); EXPECT_EQ(inspect()["warehouse"]["context_error"], "");
  auto changed = tasks(); changed["货架 A"]["x"] = 1.01;
  prepare(changed); EXPECT_NE(inspect()["warehouse"]["context_error"].get<std::string>().find("warehouse_anchor_changed"), std::string::npos);
  prepare(tasks(), "another-map"); EXPECT_NE(inspect()["warehouse"]["context_error"].get<std::string>().find("map_changed"), std::string::npos);
  changed = tasks(); changed.erase("origin"); prepare(changed);
  EXPECT_EQ(inspect()["warehouse"]["context_error"], "return_point_unconfigured");
  EXPECT_EQ(inspect()["warehouse"]["loaded_revision"], 1);
}

TEST_F(FetchStartupTest, MissingGeometryRemainsUnconfiguredAndFetchIsUnavailable)
{
  cfg["geometry"]["color_optical_origin_xy_in_base_m"] = YAML::Load("[]"); save_config();
  start(); prepare(tasks());
  EXPECT_TRUE(inspect()["warehouse"]["capabilities"]["geometry"]["color_optical_origin_xy_in_base_m"].is_null());
  EXPECT_FALSE(Json::parse(call("preview").result)["warehouse_targets"][0]["executable"].get<bool>());
  Fetch::Goal goal;goal.items.emplace_back();goal.items[0].quantity=1; goal.items[0].drug_name = "酒精";
  auto future = fetch->async_send_goal(goal);
  ASSERT_TRUE(until([&] {return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}));
  EXPECT_FALSE(future.get()); EXPECT_FALSE(inspect()["fetch_available"].get<bool>());
  EXPECT_EQ(inspect()["fetch_flow_error"], "no_executable_warehouse_target");
}

TEST_F(FetchStartupTest, LegacyConfigurationIsRejectedWithoutKillingNavigationNode)
{
  cfg["variant"] = "front"; save_config(); start();
  EXPECT_NE(inspect()["warehouse"]["fetch_config_error"].get<std::string>().find("legacy_fetch_config"), std::string::npos);
  prepare(tasks()); EXPECT_TRUE(inspect()["ready"].get<bool>());
}

TEST_F(FetchStartupTest, MissingAndOversizedFilesAreNotRetriedUntilRestart)
{
  std::filesystem::remove(dir + "/warehouse.json"); start();
  EXPECT_NE(inspect()["warehouse"]["load_error"].get<std::string>().find("warehouse_io_error"), std::string::npos);
  save_document(); EXPECT_TRUE(inspect()["warehouse"]["loaded_revision"].is_null());
  stop(); start(); EXPECT_EQ(inspect()["warehouse"]["loaded_revision"], 1);
  stop(); {std::ofstream file(dir + "/warehouse.json"); file << std::string(65537, ' ');}
  start(); EXPECT_EQ(inspect()["warehouse"]["load_error"], "warehouse_too_large");
}
}  // namespace k1muse_manager

namespace k1muse_manager
{
// Local failure branches only: no robot or full-task simulation. GRIP tests
// exchange Action results with a test server; they execute no physical motion.
class FetchBoundaryTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("inference_auto_initialize", false),
      rclcpp::Parameter("fetch_config_file", std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR) + "/fetch.default.yaml")});
    manager = std::make_shared<TaskManagerNode>(options);
    manager->active_ = std::make_shared<TaskManagerNode::Active>();
    manager->active_->is_fetch = true;
    manager->active_->fetch_lines.resize(1);
    manager->active_->fetch_lines[0].result.planned_quantity=1;
    ASSERT_FALSE(manager->gate_->service_is_ready());
  }
  void chassis_idle()
  {
    auto status=std::make_shared<ChassisStatus>();
    status->header.stamp=manager->now();
    manager->chassis_status_=status;
  }
  void missing_service(const std::string & operation, Json arguments, bool reserved, bool local)
  {
    auto task = manager->active_;
    task->business_reserved = reserved; task->local_open = local;
    bool completed = false;
    manager->web_call(operation, std::move(arguments), [&] {completed = true;});
    EXPECT_FALSE(completed);
    EXPECT_EQ(task->error, "web motion owner unavailable");
    EXPECT_EQ(task->blocked, reserved || local);
    EXPECT_EQ(task->business_reserved, reserved);
    EXPECT_EQ(task->local_open, local);
    EXPECT_EQ(task->pending, TaskManagerNode::Pending::None);
    EXPECT_EQ(manager->active_, task);
    EXPECT_FALSE(manager->task_deadline_);
  }
  void grip_failure(unsigned result, unsigned reason, unsigned fault, bool aborted, bool empty)
  {
    auto peer = std::make_shared<rclcpp::Node>("grip_result_peer");
    std::shared_ptr<rclcpp_action::ServerGoalHandle<Arm>> goal;
    auto server = rclcpp_action::create_server<Arm>(peer, "/k1muse/arm/command",
      [](const auto &, auto) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto) {return rclcpp_action::CancelResponse::REJECT;},
      [&](auto handle) {goal = handle;});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(peer); executor.add_node(manager);
    const auto until = [&](const std::function<bool()> & condition) {
        const auto end = Clock::now() + std::chrono::seconds(3);
        while (Clock::now() < end) {
          executor.spin_some(); if (condition()) {return true;}
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return condition();
      };
    ASSERT_TRUE(until([&] {return manager->arm_client_->action_server_is_ready();}));
    auto arm = std::make_shared<ArmStatus>(); arm->header.stamp = manager->now();
    auto lift = std::make_shared<LiftStatus>(); lift->header = arm->header; lift->is_homed = true;
    auto odom = std::make_shared<Odom>(); odom->header = arm->header; odom->header.frame_id = "odom";
    odom->child_frame_id = "base_link"; odom->pose.pose.orientation.w = 1;
    manager->arm_status_ = arm; manager->lift_status_ = lift; manager->odom_ = odom;
    manager->holding_ = TaskManagerNode::Holding::Empty;
    // Cover a terminal reply during cancellation: no automatic empty-grip retry.
    manager->active_->cancel = true;
    ArmGoal command; command.command = ArmGoal::GRIP;
    manager->send_arm({"grip", command});
    ASSERT_TRUE(until([&] {return bool(goal);}));
    auto reply = std::make_shared<Arm::Result>();
    reply->result = result; reply->reason = reason; reply->fault_source = fault; reply->diag_code=23;
    if (aborted) {goal->abort(reply);} else {goal->succeed(reply);}
    ASSERT_TRUE(until([&] {return manager->active_->pending == TaskManagerNode::Pending::ArmStatus;}));
    EXPECT_EQ(manager->holding_, empty ? TaskManagerNode::Holding::Empty : TaskManagerNode::Holding::Unknown);
    const auto & task=*manager->active_;
    EXPECT_EQ(task.hardware_diag["result"],result);EXPECT_EQ(task.hardware_diag["diag_code"],23);
    EXPECT_EQ(task.failure_snapshot["hardware_result"],task.hardware_diag);
    EXPECT_EQ(task.failure_snapshot["last_arm_request"]["command"],ArmGoal::GRIP);
  }
  void restock_front_cycle(unsigned slot, bool varied_lift=false,
    bool override_label=false, bool ocr_unavailable=false)
  {
    using Holding = TaskManagerNode::Holding;
    using Pending = TaskManagerNode::Pending;
    using Phase = TaskManagerNode::Phase;
    auto t=manager->active_;
    t->is_fetch=false;
    t->kind=TaskManagerNode::TaskKind::Restock;
    t->restock=std::make_unique<TaskManagerNode::RestockRun>();
    t->phase=Phase::RestockPick;
    auto & run=*t->restock;
    const std::array<std::string,4> labels{"amoxilin","buluofen","ganmaoling","jiujing"};
    const std::array<std::string,4> drugs{"阿莫西林","布洛芬胶囊","感冒灵颗粒","酒精"};
    const auto index=varied_lift?3u:slot;
    const auto & drug=drugs[override_label?2:index];
    t->target.drug=drug;
    manager->enable_ocr_=ocr_unavailable;
    if(ocr_unavailable) {
      manager->ocr_control_=manager->create_client<Control>("/test/no_ocr");
      manager->ocr_pub_=manager->create_publisher<std_msgs::msg::String>("/test/restock_ocr",1);
    }
    manager->holding_=Holding::Empty;
    manager->left_holding_=slot<2?Holding::Confirmed:Holding::Empty;
    manager->right_holding_=slot==0?Holding::Confirmed:Holding::Empty;
    auto & config=manager->config_;
    config.geometry.camera_xy=std::array<double,2>{0,0};
    config.geometry.camera_rotation=std::array<double,4>{0,0,0,1};
    config.front.align_lift=false;
    config.front.minimum={.10,-.10,-.10};
    config.front.maximum={.36,.10,.20};
    config.front.poses["ready"]=config.front.poses["carry"]={.24,0,.18,config.front.roll,0};
    auto & restock=manager->restock_config_;
    restock.area={-.25,.25,0,.40};
    for(std::size_t i=0;i<labels.size();++i) {restock.class_drug.emplace(labels[i],drugs[i]);}
    if(override_label) {restock.drug_override=drug;}
    restock.boxes[drug]={};
    restock.layers.emplace_back().target=&t->target;
    run.optical_to_arm.emplace().rotation.w=1;

    auto arm=std::make_shared<ArmStatus>();
    auto lift=std::make_shared<LiftStatus>();
    auto odom=std::make_shared<Odom>();
    lift->is_homed=true; lift->current_z=varied_lift?.175:.18;
    odom->header.frame_id="odom";odom->child_frame_id="base_link";odom->pose.pose.orientation.w=1;
    manager->arm_status_=arm;manager->lift_status_=lift;manager->odom_=odom;
    const auto update_status=[&] {
      arm->header.stamp=lift->header.stamp=odom->header.stamp=manager->now();
    };
    update_status();
    auto targets=std::make_shared<D3>();
    targets->header=arm->header;
    targets->header.frame_id="arm_base";
    auto & box=targets->detections.emplace_back();
    box.id="1";
    box.bbox.center.position.x=.311218;
    box.bbox.center.position.z=.10;
    box.results.emplace_back().hypothesis.class_id=override_label?"red_box":labels[index];
    if(!override_label) {
      auto unknown=box;
      unknown.id="2";
      unknown.bbox.center.position.x=.22;
      unknown.results.front().hypothesis.class_id="unmapped";
      targets->detections.insert(targets->detections.begin(),std::move(unknown));
    }
    manager->on_targets(targets);
    ASSERT_EQ(run.slot,slot);
    EXPECT_EQ(manager->restock_status(*t)["identification_source"],override_label?"override":"yolo_map");
    if(ocr_unavailable) {
      ASSERT_EQ(t->ocr.size(),1u);
      EXPECT_EQ(t->ocr[0]["expected_drug"],drug);
      EXPECT_EQ(t->ocr[0]["diagnosis"],"unavailable");
      auto text=t->ocr[0];
      text["status"]="completed";text["error"]="";
      text["texts"]=Json::array({{{"raw_text","酒精"}}});
      manager->on_ocr(std::move(text));
      EXPECT_EQ(t->ocr[0]["texts"][0]["raw_text"],"酒精");
      EXPECT_EQ(run.drug,drug);
    }
    ASSERT_EQ(t->phase,Phase::Grasp)<<t->error;
    ASSERT_EQ(t->pending,Pending::Arm)<<t->error;
    EXPECT_EQ(t->arm_goal.command,slot==0?ArmGoal::FRONT_PICK_HOLD:
      slot==2?ArmGoal::FRONT_PICK_PLACE_LEFT:ArmGoal::FRONT_PICK_PLACE_RIGHT);
    EXPECT_NEAR(t->arm_goal.x,.336218,1e-6);
    EXPECT_NEAR(t->arm_goal.z,.10,1e-6);
    EXPECT_FLOAT_EQ(t->arm_goal.expected_lift_z_m,lift->current_z);
    EXPECT_EQ(run.picked,0u);
    t->nav_active=true; // Inspect the pickup before the next observation.
    t->pending=Pending::ArmStatus;
    t->hardware_result=true;
    update_status();
    manager->check_hardware();
    EXPECT_EQ(t->phase,Phase::RestockPlatformReset);
    EXPECT_EQ(run.picked,1u);
    EXPECT_EQ(manager->cargo_drugs_[slot],drug);
    EXPECT_EQ(manager->holding_,slot==0?Holding::Confirmed:Holding::Empty);
    EXPECT_FALSE(manager->motion_inhibited_);
    t->nav_active=false;
    t->transport_prepared=true;
    run.anchor_lift=.25;
    manager->advance_restock();
    EXPECT_EQ(t->pending,Pending::Lift);
    EXPECT_EQ(t->next_phase,Phase::RestockObserve);
    EXPECT_DOUBLE_EQ(t->lift_goal,run.anchor_lift);
  }
  void restock_placement_end(bool loaded)
  {
    using Phase = TaskManagerNode::Phase;
    auto task=manager->active_;
    task->is_fetch=false;
    task->kind=TaskManagerNode::TaskKind::Restock;
    task->phase=Phase::RestockSelect;
    task->restock=std::make_unique<TaskManagerNode::RestockRun>();
    auto & run=*task->restock;
    auto & cfg=manager->restock_config_;
    task->target.drug="red";
    cfg.layers.emplace_back().target=&task->target;
    run.placement_only=true;
    run.layer=&cfg.layers.front();
    run.cursor=run.layer->band[1];
    run.shelved=loaded?1:2;
    run.remaining="empty";
    manager->holding_=TaskManagerNode::Holding::Empty;
    if(loaded) {manager->cargo_drugs_[1]="red";}
    manager->advance_restock();
    ASSERT_FALSE(manager->active_);
    const auto & result=manager->last_result_.at("restock");
    EXPECT_EQ(result.at("status"),loaded?"failed":"succeeded");
    EXPECT_EQ(result.at("shelved_quantity"),loaded?1:2);
    EXPECT_EQ(result.at("return_status"),"not_started");
  }
  void restock_finish_batch(unsigned picked, bool carrying, bool observed)
  {
    using Phase=TaskManagerNode::Phase;
    using Holding=TaskManagerNode::Holding;
    using Pending=TaskManagerNode::Pending;
    auto peer=std::make_shared<rclcpp::Node>("restock_last_batch_peer");
    auto gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [](Control::Request::SharedPtr,Control::Response::SharedPtr reply){reply->accepted=true;});
    ASSERT_TRUE(manager->gate_->wait_for_service(std::chrono::seconds(2)));

    auto task=manager->active_;
    task->is_fetch=false;task->kind=TaskManagerNode::TaskKind::Restock;
    task->transport_prepared=true;task->restock=std::make_unique<TaskManagerNode::RestockRun>();
    auto & run=*task->restock;
    run.picked=picked;run.remaining="present";
    manager->holding_=manager->right_holding_=Holding::Empty;
    manager->left_holding_=carrying?Holding::Confirmed:Holding::Empty;

    const auto complete_leg=[&] {
      task->nav_active=false;task->pending=Pending::None;manager->gate_state_.clear();
      if(manager->deadline_) {manager->deadline_->cancel();manager->deadline_.reset();}
    };

    if(picked==3 && !carrying) {
      task->phase=Phase::RestockSelect;
      run.shelved=3;
      manager->advance_restock();
      ASSERT_EQ(task->next_phase,Phase::RestockPlatform);
      complete_leg();
      ++run.batch;
    }

    WarehouseTarget box;box.drug="drug";
    SurveyLayer layer;layer.left_pose=WarehousePose{0,0,0};
    if(carrying) {
      manager->cargo_drugs_[2]=box.drug;
      manager->restock_config_.layers.push_back({&box,&layer,{0,.4},0,0,0,0,0,{}});
    }
    task->phase=Phase::RestockPick;
    task->barrier=manager->now().nanoseconds()-1000000;
    if(observed) {
      auto frame=std::make_shared<D3>();frame->header.stamp=manager->now();frame->header.frame_id="arm_base";
      run.targets=frame;
    }
    manager->restock_pick_timeout();
    if(!observed) {
      EXPECT_EQ(task->error,"restock_platform_review");
      EXPECT_EQ(run.return_status,"not_started");
      return;
    }
    ASSERT_TRUE(task->error.empty())<<task->error;
    EXPECT_EQ(run.remaining,"no_target");
    if(carrying) {
      ASSERT_EQ(task->next_phase,Phase::RestockShelf);
      complete_leg();
      manager->left_holding_=Holding::Empty;manager->cargo_drugs_[2].clear();
      run.shelved=picked;run.cursor=run.layer->band[1];
      manager->advance_restock();
    }
    EXPECT_EQ(task->next_phase,Phase::Finish);
    EXPECT_EQ(run.return_status,"running");
  }
  void restock_return_boxes(bool hand_full, bool unknown)
  {
    using Phase=TaskManagerNode::Phase;
    using Holding=TaskManagerNode::Holding;
    using Pending=TaskManagerNode::Pending;
    auto peer=std::make_shared<rclcpp::Node>("restock_return_peer");
    auto gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [this](Control::Request::SharedPtr req,Control::Response::SharedPtr r){
        r->accepted=true;r->operation_id=req->request_id;
        r->result=Json{{"stopped",true},{"odom_stamp_ns",rclcpp::Time(manager->odom_->header.stamp).nanoseconds()}}.dump();
      });
    ASSERT_TRUE(manager->gate_->wait_for_service(std::chrono::seconds(2)));
    auto t=manager->active_;
    t->is_fetch=false;t->kind=TaskManagerNode::TaskKind::Restock;
    t->phase=Phase::RestockSelect;t->transport_prepared=true;
    t->restock=std::make_unique<TaskManagerNode::RestockRun>();
    auto & r=*t->restock;
    r.remaining="present";
    WarehouseTarget red,blue;
    red.drug="red";blue.drug="blue";
    SurveyLayer geometry;
    geometry.left_pose=WarehousePose{0,0,0};
    auto & layers=manager->restock_config_.layers;
    layers.resize(3);
    layers[0].target=layers[1].target=&red;layers[2].target=&blue;
    for(auto & layer:layers) {layer.geometry=&geometry;layer.band={0,.4};}
    r.layer=&layers[0];r.cursor=.4;
    manager->holding_=hand_full?Holding::Confirmed:Holding::Empty;
    manager->right_holding_=Holding::Confirmed;manager->left_holding_=Holding::Confirmed;
    manager->cargo_drugs_={hand_full?"red":"","blue","red"};

    const auto bypass_leg=[&] {
      t->nav_active=false;t->pending=Pending::None;manager->gate_state_.clear();
      manager->deadline_.reset();
    };
    manager->advance_restock();
    ASSERT_EQ(r.layer,&layers[1]);
    EXPECT_TRUE(r.unplaced.empty());
    bypass_leg();
    r.cursor=.4;r.search_unknown=unknown;
    manager->advance_restock();
    EXPECT_EQ(r.unplaced.at("red"),unknown?"unconfirmed":"full");
    ASSERT_EQ(manager->active_,t);
    if(hand_full) {
      ASSERT_TRUE(t->delivery_run);
      EXPECT_EQ(t->delivery_run->sources,(std::vector<std::size_t>{0}));
      manager->complete_delivery_item();
      EXPECT_EQ(r.returned,1u);
      bypass_leg();
      t->phase=Phase::DeliveryWithdraw;t->transport_prepared=true;
      manager->config_.delivery.retreat_distance=0;
      manager->odom_=std::make_shared<Odom>();
      manager->advance_restock();
    }
    EXPECT_FALSE(t->delivery_run);
    EXPECT_EQ(r.layer,&layers[2]);
    EXPECT_EQ(r.slot,1u);
    bypass_leg();
    manager->right_holding_=Holding::Empty;manager->cargo_drugs_[1].clear();
    r.shelved=1;
    manager->advance_restock();
    ASSERT_TRUE(t->delivery_run);
    EXPECT_EQ(t->delivery_run->sources,(std::vector<std::size_t>{2}));
    manager->complete_delivery_item();
    EXPECT_EQ(r.shelved,1u);
    EXPECT_EQ(r.returned,hand_full?2u:1u);
    EXPECT_TRUE(manager->cargo_drugs_[2].empty());
    bypass_leg();
    t->phase=Phase::DeliveryWithdraw;t->transport_prepared=true;
    manager->config_.delivery.retreat_distance=0;
    manager->odom_=std::make_shared<Odom>();
    manager->advance_restock();
    EXPECT_EQ(t->next_phase,Phase::Finish);
    EXPECT_EQ(r.return_status,"running");
    EXPECT_FALSE(t->delivery_run);
  }
  void vision_setup(bool no_qr)
  {
    manager->config_.no_qr=no_qr;
    manager->config_.geometry.camera_xy=std::array<double,2>{.14,0};
    manager->config_.geometry.camera_rotation=std::array<double,4>{.5,-.5,.5,-.5};
    // Geometry cases start after the depth-session handoff; mode RPCs have separate coverage.
    auto t=manager->active_;t->depth_mode="both";t->phase=TaskManagerNode::Phase::Scan;
    t->target.observation_pose=WarehousePose{0,0,0};
    t->target.fetch=WarehouseFetch{};t->target.fetch->search_min_m=0;t->target.fetch->search_max_m=.25;
    t->target.fetch->roi=std::array<double,4>{0,0,1,1};
    t->target.fetch->class_id="5";t->expected_class="5";
    t->target.shelf_id="A";t->target.layer=1;t->target.left_marker_id=0;t->target.right_marker_id=1;t->barrier=manager->now().nanoseconds()-1;
    auto arm=std::make_shared<ArmStatus>();arm->header.stamp=manager->now();
    auto lift=std::make_shared<LiftStatus>();lift->header=arm->header;lift->is_homed=true;
    auto odom=std::make_shared<Odom>();odom->header=arm->header;odom->header.frame_id="odom";
    odom->child_frame_id="base_link";odom->pose.pose.position.x=1;odom->pose.pose.position.y=2;
    odom->pose.pose.orientation.z=std::sin(.35);odom->pose.pose.orientation.w=std::cos(.35);
    manager->arm_status_=arm;manager->lift_status_=lift;manager->odom_=odom;
    if(no_qr) {manager->scan();}
    else {manager->tf_buffer_=std::make_unique<tf2_ros::Buffer>(manager->get_clock());t->cv_maybe=true;}
  }
  void map_transform()
  {
    geometry_msgs::msg::TransformStamped transform;transform.header=manager->odom_->header;
    transform.child_frame_id="map";transform.transform.rotation=manager->odom_->pose.pose.orientation;
    transform.transform.translation.x=1;transform.transform.translation.y=2;
    ASSERT_TRUE(manager->tf_buffer_->setTransform(transform,"test"));
  }
  std::shared_ptr<sensor_msgs::msg::CameraInfo> camera_info()
  {
    auto info=std::make_shared<sensor_msgs::msg::CameraInfo>();info->header.stamp=manager->now();
    info->header.frame_id="camera_color_optical_frame";info->width=640;info->height=480;return info;
  }
  void no_qr_preparation()
  {
    vision_setup(true);auto t=manager->active_;auto timeout=manager->task_deadline_;
    ASSERT_TRUE(manager->camera_info_sub_);EXPECT_FALSE(manager->cv_sub_);EXPECT_FALSE(t->cv_maybe);
    manager->on_camera_info(camera_info()); // TF has not arrived; remain stopped and bounded.
    EXPECT_FALSE(t->search_ready);EXPECT_EQ(t->phase,TaskManagerNode::Phase::Scan);
    EXPECT_EQ(manager->task_deadline_,timeout);
    map_transform();auto info=camera_info();info->header.stamp=manager->now()-rclcpp::Duration::from_seconds(1);
    manager->on_camera_info(info);EXPECT_FALSE(t->search_ready);
    manager->on_camera_info(camera_info());
    EXPECT_TRUE(t->search_ready);EXPECT_FALSE(t->left_confirmed);EXPECT_FALSE(t->right_reached);
    EXPECT_FALSE(t->cv_maybe);EXPECT_FALSE(manager->cv_sub_);EXPECT_FALSE(manager->camera_info_sub_);
    EXPECT_FALSE(manager->tf_buffer_);EXPECT_FALSE(manager->tf_listener_);EXPECT_FALSE(manager->task_deadline_);
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Detect);EXPECT_EQ(t->width,640);EXPECT_EQ(t->height,480);
    EXPECT_NEAR(t->right_x,std::sin(.7),1e-9);EXPECT_NEAR(t->right_y,-std::cos(.7),1e-9);
    EXPECT_NEAR(t->shelf_odom_x,1,1e-9);EXPECT_NEAR(t->shelf_odom_y,2,1e-9);
    EXPECT_NEAR(t->shelf_yaw,.7,1e-9);EXPECT_NEAR(t->camera_right_sign,1,1e-9);
    EXPECT_NEAR(t->right_limit_m,.25,1e-9);
    // Pause/resume and re-observation reuse frozen geometry, never enable CV.
    t->depth_mode="off";manager->stop_vision([]{});
    t->depth_mode="both";t->phase=TaskManagerNode::Phase::Scan;manager->scan();
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Detect);EXPECT_FALSE(manager->camera_info_sub_);EXPECT_FALSE(t->cv_maybe);
    t->yolo_maybe=true;auto detections=std::make_shared<D2>();detections->header=camera_info()->header;
    vision_msgs::msg::Detection2D detection;detection.header=detections->header;detection.id="target";
    detection.bbox.center.position.x=384;detection.bbox.center.position.y=240;
    detection.bbox.size_x=30;detection.bbox.size_y=30;
    vision_msgs::msg::ObjectHypothesisWithPose hypothesis;hypothesis.hypothesis.class_id="5";hypothesis.hypothesis.score=.9;
    detection.results.push_back(hypothesis);detections->detections.push_back(detection);manager->on_detections(detections);
    EXPECT_TRUE(t->candidate.valid);EXPECT_NEAR(t->candidate.q,.6,1e-9);
  }
  void mcu_success_needs_fresh_idle_not_second_precision_gate()
  {
    vision_setup(true);auto t=manager->active_;
    t->nav_active=true;t->hardware_result=true;t->phase=TaskManagerNode::Phase::Grasp;
    t->target.fetch->grasp="front";
    t->sent_stamp=manager->now().nanoseconds()-1;
    auto arm=std::make_shared<ArmStatus>(*manager->arm_status_);arm->header.stamp=manager->now();
    arm->current_gripper_rad=.8;arm->current_x=.5;manager->arm_status_=arm;
    auto lift=std::make_shared<LiftStatus>(*manager->lift_status_);lift->header.stamp=manager->now();
    lift->current_z=.12;manager->lift_status_=lift;
    t->arm_goal.command=ArmGoal::GRIPPER;t->arm_goal.target_rad=1;
    t->pending=TaskManagerNode::Pending::ArmStatus;manager->check_hardware();
    EXPECT_EQ(t->pending,TaskManagerNode::Pending::None);
    t->arm_goal.command=ArmGoal::MOVE_POSE;
    const auto & ready=manager->profile().poses.at("ready");
    t->arm_goal.x=ready[0];t->arm_goal.y=ready[1];t->arm_goal.z=ready[2];
    t->arm_goal.roll=ready[3];t->arm_goal.pitch=ready[4];manager->motion_inhibited_=true;
    t->pending=TaskManagerNode::Pending::ArmStatus;manager->check_hardware();
    EXPECT_EQ(t->pending,TaskManagerNode::Pending::None);EXPECT_FALSE(manager->motion_inhibited_);
    t->lift_goal=.1;t->pending=TaskManagerNode::Pending::LiftStatus;t->cancel=true;
    manager->check_hardware();EXPECT_EQ(t->pending,TaskManagerNode::Pending::None);
    t->pending=TaskManagerNode::Pending::ArmStatus;t->sent_stamp=manager->now().nanoseconds()+100;
    manager->check_hardware();EXPECT_EQ(t->pending,TaskManagerNode::Pending::ArmStatus);
  }
  void qr_measured_lateral_move(double lateral, bool right=false)
  {
    vision_setup(true);map_transform();manager->on_camera_info(camera_info());manager->cancel_deadline();
    auto t=manager->active_;manager->config_.no_qr=false;t->cv_maybe=true;
    t->phase=TaskManagerNode::Phase::Scan;t->scan_started=true;t->budget_tick=Clock::now();
    auto peer=std::make_shared<rclcpp::Node>("qr_move_peer");
    auto gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [this](Control::Request::SharedPtr req,Control::Response::SharedPtr r){
        r->accepted=true;r->operation_id=req->request_id;
        r->result=Json{{"stopped",true},{"odom_stamp_ns",rclcpp::Time(manager->odom_->header.stamp).nanoseconds()}}.dump();
      });
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(peer);executor.add_node(manager);
    const auto until=[&](auto condition){const auto end=Clock::now()+std::chrono::seconds(2);
      while(Clock::now()<end){executor.spin_some();if(condition())return true;std::this_thread::sleep_for(std::chrono::milliseconds(1));}return condition();};
    ASSERT_TRUE(until([&]{return manager->gate_->service_is_ready();}));
    const double origin_x=t->shelf_odom_x,origin_y=t->shelf_odom_y;
    if(right) {
      t->left_confirmed=true;t->phase=TaskManagerNode::Phase::Detect;
      t->target.fetch->search_max_m=.05; // Endpoint positioning may extend past blind-search bound.
      const auto ns=manager->now().nanoseconds();
      Json cv={{"header",{{"stamp",{{"sec",ns/1000000000},{"nanosec",ns%1000000000}}},
        {"frame_id",t->image_frame}}},{"image_width",t->width},{"image_height",t->height},
        {"markers",Json::array({{{"id",*t->target.right_marker_id},{"corners",{{300,100},{320,100},{320,120},{300,120}}}}})}};
      auto observation=std::make_shared<std_msgs::msg::String>();observation->data=cv.dump();
      chassis_idle();manager->on_cv(observation);
      EXPECT_FALSE(t->right_reached);EXPECT_TRUE(t->locating_right);
      ASSERT_TRUE(until([&]{return t->phase==TaskManagerNode::Phase::Scan && t->pending==TaskManagerNode::Pending::None;}));
    }
    auto point=std::make_shared<D3>();point->header.frame_id=t->image_frame;point->header.stamp=manager->now();
    vision_msgs::msg::Detection3D d;d.header=point->header;d.id=right?"A/1/right":"A/1/left";
    d.bbox.center.position.x=-lateral;d.bbox.center.position.z=.3;point->detections={d};
    const auto before=manager->odom_->pose.pose.position;
    const double yaw=2*std::atan2(manager->odom_->pose.pose.orientation.z,manager->odom_->pose.pose.orientation.w);
    manager->on_qr_point(point);
    EXPECT_NEAR(t->move_x-before.x,-std::sin(yaw)*lateral,1e-9);
    EXPECT_NEAR(t->move_y-before.y,std::cos(yaw)*lateral,1e-9);
    ASSERT_TRUE(until([&]{return t->pending==TaskManagerNode::Pending::Local;}));
    EXPECT_EQ(t->left_confirmed,right);EXPECT_FALSE(t->right_reached);EXPECT_EQ(t->qr_moves,1u);
    auto odom=std::make_shared<Odom>(*manager->odom_);odom->header.stamp=manager->now();
    odom->pose.pose.position.x=t->move_x;odom->pose.pose.position.y=t->move_y;manager->odom_=odom;
    chassis_idle();manager->local_tick();
    ASSERT_TRUE(until([&]{return !t->local_open && t->pending==TaskManagerNode::Pending::None;}));
    manager->on_qr_point(point);EXPECT_EQ(t->left_confirmed,right);EXPECT_FALSE(t->right_reached); // Old pre-stop depth cannot confirm.
    point->header.stamp=manager->now();point->detections[0].header=point->header;
    point->detections[0].bbox.center.position.x=0;
    manager->on_qr_point(point);EXPECT_TRUE(t->left_confirmed);
    if(right) {
      EXPECT_TRUE(t->right_reached);EXPECT_TRUE(t->boundary_wait);EXPECT_FALSE(t->locating_right);
      EXPECT_NEAR(t->shelf_odom_x,origin_x,1e-9);EXPECT_NEAR(t->shelf_odom_y,origin_y,1e-9);
      EXPECT_NEAR(t->right_limit_m,-lateral,1e-9);
      t->candidate.stamp=manager->now().nanoseconds();t->cv_frame_stamp=t->candidate.stamp;
      manager->local_tick();EXPECT_TRUE(t->error.empty());EXPECT_EQ(t->phase,TaskManagerNode::Phase::Withdraw);
    } else {EXPECT_NEAR(t->search_offset,0,1e-9);}
    executor.remove_node(manager);executor.remove_node(peer);
  }
  void qr_still_required()
  {
    vision_setup(false);map_transform();auto t=manager->active_;
    const auto info=camera_info();const auto ns=rclcpp::Time(info->header.stamp).nanoseconds();
    Json frame={{"header",{{"stamp",{{"sec",ns/1000000000},{"nanosec",ns%1000000000}}},
      {"frame_id",info->header.frame_id}}},{"image_width",640},{"image_height",480},{"markers",Json::array()}};
    auto observation=std::make_shared<std_msgs::msg::String>();observation->data=frame.dump();manager->on_cv(observation);
    EXPECT_FALSE(t->search_ready);EXPECT_FALSE(t->left_confirmed);EXPECT_EQ(t->phase,TaskManagerNode::Phase::Scan);
    frame["header"]["stamp"]["nanosec"]=ns%1000000000+1;
    frame["markers"].push_back({{"id",0},
      {"corners",{{10,10},{30,10},{30,30},{10,30}}}});
    observation->data=frame.dump();manager->on_cv(observation);
    EXPECT_TRUE(t->search_ready);EXPECT_FALSE(t->left_confirmed);EXPECT_EQ(t->phase,TaskManagerNode::Phase::Scan);
    auto point=std::make_shared<D3>();point->header=info->header;point->header.stamp.nanosec+=2;
    vision_msgs::msg::Detection3D d;d.header=point->header;d.id="B/1/left";d.bbox.center.position.z=.3;
    point->detections={d};manager->on_qr_point(point);EXPECT_FALSE(t->left_confirmed);
    point->detections[0].id="A/1/left";manager->on_qr_point(point);
    EXPECT_TRUE(t->left_confirmed);EXPECT_EQ(t->phase,TaskManagerNode::Phase::Detect);
    EXPECT_NEAR(t->search_offset,0,1e-9);EXPECT_FALSE(manager->qr_point_sub_);
    EXPECT_FALSE(manager->camera_info_sub_);
  }
  void cleanup_camera_preparation()
  {
    vision_setup(true);manager->stop_vision([]{});
    EXPECT_FALSE(manager->camera_info_sub_);EXPECT_FALSE(manager->tf_buffer_);EXPECT_FALSE(manager->tf_listener_);
    EXPECT_FALSE(manager->active_->search_ready);EXPECT_FALSE(manager->active_->cv_maybe);
    manager->cancel_deadline();
  }
  void no_qr_motion_limits(bool framing = false)
  {
    vision_setup(true);map_transform();manager->on_camera_info(camera_info());
    auto t=manager->active_;ASSERT_TRUE(t->search_ready);
    auto peer=std::make_shared<rclcpp::Node>("no_qr_motion_observer");
    auto gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [this](Control::Request::SharedPtr req,Control::Response::SharedPtr r){
        r->accepted=true;r->operation_id=req->request_id;
        r->result=Json{{"stopped",true},{"odom_stamp_ns",rclcpp::Time(manager->odom_->header.stamp).nanoseconds()}}.dump();
      });
    geometry_msgs::msg::TwistStamped latest;unsigned received=0;
    auto subscription=peer->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/k1muse/task/cmd_vel",1,[&](geometry_msgs::msg::TwistStamped::ConstSharedPtr m){latest=*m;++received;});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(peer);executor.add_node(manager);
    const auto until=[&](const std::function<bool()> & condition) {
        const auto end=Clock::now()+std::chrono::seconds(3);
        while(Clock::now()<end) {
          executor.spin_some();if(condition()) {return true;}
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }return condition();
      };
    ASSERT_TRUE(until([&]{return manager->local_pub_->get_subscription_count()>0 && manager->gate_->service_is_ready();}));
    auto arm=std::make_shared<ArmStatus>(*manager->arm_status_);arm->header.stamp=manager->now();manager->arm_status_=arm;
    auto lift=std::make_shared<LiftStatus>(*manager->lift_status_);lift->header.stamp=arm->header.stamp;manager->lift_status_=lift;
    auto odom=std::make_shared<Odom>(*manager->odom_);odom->header.stamp=arm->header.stamp;manager->odom_=odom;
    t->local_open=true;t->pending=TaskManagerNode::Pending::Local;t->local_purpose=TaskManagerNode::LocalPurpose::Search;
    t->previous_x=1;t->previous_y=2;t->previous_yaw=.7;
    if(framing) {
      t->phase=TaskManagerNode::Phase::Align;t->local_purpose=TaskManagerNode::LocalPurpose::Search;
      t->framing_started=true;t->budget_tick=Clock::now();manager->config_.framing.max_frame_age=.20;
      const auto tick=[&](double age,bool valid) {
          const auto before=received;t->candidate.stamp=manager->now().nanoseconds()-int64_t(age*1e9);
          t->candidate.valid=valid;t->candidate.q=.8;manager->local_tick();
          EXPECT_TRUE(until([&]{return received>before;}));
        };
      tick(.22,true);EXPECT_FALSE(t->tracking_lost);
      EXPECT_DOUBLE_EQ(latest.twist.linear.x,0);EXPECT_DOUBLE_EQ(latest.twist.linear.y,0);
      tick(0,true);EXPECT_DOUBLE_EQ(latest.twist.linear.y,0);EXPECT_TRUE(t->error.empty());
      tick(.235,true);EXPECT_TRUE(t->error.empty());
      EXPECT_DOUBLE_EQ(latest.twist.linear.x,0);EXPECT_DOUBLE_EQ(latest.twist.linear.y,0);
      tick(0,false);EXPECT_DOUBLE_EQ(latest.twist.linear.y,0);EXPECT_TRUE(t->error.empty());
      tick(.235,false);EXPECT_TRUE(t->error.empty());
      tick(0,true);EXPECT_FALSE(t->tracking_lost);EXPECT_TRUE(t->error.empty());
      // Waiting on stale input remains bounded by the original total budget.
      t->framing_elapsed=manager->config_.framing.timeout;
      tick(.235,true);EXPECT_EQ(t->error,"search/framing budget exhausted");
      return;
    }
    t->candidate.stamp=manager->now().nanoseconds(); // Empty, fresh YOLO frame permits search.
    manager->local_tick();ASSERT_TRUE(until([&]{return received>=1;}));
    EXPECT_NEAR(latest.twist.linear.x,0,1e-9);EXPECT_NEAR(latest.twist.linear.y,-manager->config_.speed,1e-9);
    t->candidate.stamp=1;manager->local_tick();ASSERT_TRUE(until([&]{return received>=2;}));
    EXPECT_DOUBLE_EQ(latest.twist.linear.x,0);EXPECT_DOUBLE_EQ(latest.twist.linear.y,0);
    // A target lost before the first Align tick must not resume rightward search.
    t->locked_id="first";t->candidate.stamp=manager->now().nanoseconds();
    const auto before_loss=received;manager->local_tick();ASSERT_TRUE(until([&]{return received>before_loss;}));
    EXPECT_DOUBLE_EQ(latest.twist.linear.x,0);EXPECT_DOUBLE_EQ(latest.twist.linear.y,0);
    t->locked_id.clear();
    manager->config_.no_qr=false;t->candidate.stamp=manager->now().nanoseconds();
    const auto before_cv=received;manager->local_tick();ASSERT_TRUE(until([&]{return received>before_cv;}));
    EXPECT_DOUBLE_EQ(latest.twist.linear.y,0); // Default mode still stops on missing CV frames.
    manager->config_.no_qr=true;
    odom->pose.pose.position.x=1+.25*t->right_x;odom->pose.pose.position.y=2+.25*t->right_y;
    chassis_idle();manager->local_tick();
    ASSERT_TRUE(until([&]{return !t->local_open && t->pending==TaskManagerNode::Pending::None;}));
    EXPECT_TRUE(t->error.empty());EXPECT_TRUE(t->boundary_wait);
    t->candidate.stamp=manager->now().nanoseconds();manager->local_tick();
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Withdraw);
    EXPECT_FALSE(t->right_reached); // Distance limit never claims an observed QR boundary.
  }
  void tracking_setup()
  {
    vision_setup(true);map_transform();manager->on_camera_info(camera_info());manager->cancel_deadline();
    auto t=manager->active_;t->pending=TaskManagerNode::Pending::None;t->yolo_maybe=true;
  }
  std::shared_ptr<D2> target_frame(std::initializer_list<std::pair<std::string,double>> boxes)
  {
    auto message=std::make_shared<D2>();message->header=camera_info()->header;
    for(const auto & box:boxes) {
      vision_msgs::msg::Detection2D detection;detection.header=message->header;detection.id=box.first;
      detection.bbox.center.position.x=box.second*640;detection.bbox.center.position.y=240;
      detection.bbox.size_x=30;detection.bbox.size_y=30;
      vision_msgs::msg::ObjectHypothesisWithPose result;result.hypothesis.class_id="5";result.hypothesis.score=.9;
      detection.results.push_back(result);message->detections.push_back(detection);
    }
    return message;
  }
  void first_target_lock(bool mirrored=false)
  {
    tracking_setup();auto t=manager->active_;t->camera_right_sign=mirrored?-1:1;
    // First eligible in search order, regardless of array order, ID number or distance to 60%.
    auto frame=target_frame({{"1",.60},{"21",.35},{"32",.85},{"bad",.20}});
    frame->detections.back().results.front().hypothesis.score=.1;
    manager->on_detections(frame);const std::string expected=mirrored?"32":"21";
    EXPECT_EQ(t->locked_id,expected);EXPECT_EQ(t->candidate.id,expected);
    frame=target_frame({{"new",.60},{expected,mirrored?.90:.30}});manager->on_detections(frame);
    EXPECT_EQ(t->candidate.id,expected);EXPECT_FALSE(t->tracking_lost);
    t->candidate={};t->barrier=manager->now().nanoseconds(); // A stop/reobserve keeps the lock.
    manager->on_detections(target_frame({{"new",.60},{expected,.8}}));EXPECT_EQ(t->candidate.id,expected);
  }
  void target_recovery(bool waiting)
  {
    if(waiting) {distance_setup(.25);manager->active_->candidate={};} else {tracking_setup();}
    auto t=manager->active_;t->phase=waiting?TaskManagerNode::Phase::Align:TaskManagerNode::Phase::Detect;t->waiting_point=waiting;
    manager->on_detections(target_frame({{"first",.8}}));ASSERT_EQ(t->locked_id,"first");
    if(waiting) {t->last_point={{"id","first"}};}  // Recovery after a measured target.
    t->framing_elapsed=1.25;
    manager->on_detections(target_frame({{"other",.6}}));
    EXPECT_FALSE(t->candidate.valid);EXPECT_TRUE(t->tracking_lost);EXPECT_EQ(t->reacquisitions,1u);
    const auto start=t->lost_since;t->lost_since=Clock::now()-std::chrono::milliseconds(1900);
    for(int i=0;i<12;++i) {manager->on_detections(target_frame({{"other",.6}}));}
    EXPECT_EQ(t->locked_id,"first");EXPECT_FALSE(t->candidate.valid);EXPECT_TRUE(t->error.empty());
    EXPECT_EQ(t->reacquisitions,1u);EXPECT_LT(t->lost_since,start);
    manager->on_detections(target_frame({{"other",.6},{"first",.82}}));
    EXPECT_EQ(t->candidate.id,"first");EXPECT_FALSE(t->tracking_lost);
    manager->on_detections(target_frame({{"other",.6}}));EXPECT_EQ(t->reacquisitions,2u);
    t->lost_since=Clock::now()-std::chrono::milliseconds(2100);
    // No candidate even after two seconds: wait under the original stage budget.
    auto empty=target_frame({});manager->on_detections(empty);EXPECT_EQ(t->locked_id,"first");
    auto repeated=target_frame({{"other",.6}});repeated->header=empty->header;
    repeated->detections.front().header=empty->header;manager->on_detections(repeated);
    EXPECT_EQ(t->locked_id,"first"); // Duplicate source stamp cannot trigger a switch.
    auto stale=target_frame({{"other",.6}});stale->header.stamp=manager->now()-rclcpp::Duration::from_seconds(2);
    stale->detections.front().header=stale->header;manager->on_detections(stale);EXPECT_EQ(t->locked_id,"first");
    t->targets=std::make_shared<D3>();t->target_stamp=42;
    t->candidates.push_back({42,"first",t->image_frame,"5",.6,.9,true});
    auto replacement=target_frame({{"other",.8}});manager->on_detections(replacement);
    if(waiting) {
      EXPECT_EQ(t->locked_id,"first"); // 2D alone cannot replace an Align lock.
      manager->on_targets(depth_frame(*replacement,"other",{.36,.01,.10}));
    }
    EXPECT_EQ(t->locked_id,"other");EXPECT_EQ(t->candidate.id,"other");EXPECT_FALSE(t->tracking_lost);
    EXPECT_TRUE(t->candidates.empty());
    EXPECT_FALSE(t->targets);
    if(waiting) {EXPECT_EQ(t->target_stamp,rclcpp::Time(replacement->header.stamp).nanoseconds());}
    else {EXPECT_EQ(t->target_stamp,0);}
    EXPECT_DOUBLE_EQ(t->framing_elapsed,1.25);EXPECT_TRUE(t->error.empty());
    // Once switched, a returning previous ID must not steal the new lock.
    manager->on_detections(target_frame({{"first",.6},{"other",.8}}));EXPECT_EQ(t->candidate.id,"other");
  }
  void initial_target_loss_resumes_search()
  {
    tracking_setup();auto t=manager->active_;
    manager->on_detections(target_frame({{"first",.6}}));ASSERT_EQ(t->locked_id,"first");
    t->phase=TaskManagerNode::Phase::Align;t->framing_started=true;t->waiting_point=true;
    t->search_offset=.1;t->search_elapsed=.5;
    auto empty=target_frame({});t->barrier=rclcpp::Time(empty->header.stamp).nanoseconds();
    manager->on_detections(empty);
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Align);EXPECT_EQ(t->locked_id,"first");
    manager->on_detections(target_frame({}));
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Detect);
    EXPECT_TRUE(t->locked_id.empty());EXPECT_FALSE(t->waiting_point);EXPECT_FALSE(t->framing_started);
    EXPECT_FALSE(t->candidate.valid);EXPECT_FALSE(t->tracking_lost);
    EXPECT_DOUBLE_EQ(t->search_offset,.1);EXPECT_DOUBLE_EQ(t->search_elapsed,.5);
    manager->on_detections(target_frame({{"next",.6}}));EXPECT_EQ(t->locked_id,"next");
  }
  void defer_target_switch_during_approach()
  {
    tracking_setup();auto t=manager->active_;t->phase=TaskManagerNode::Phase::Align;
    manager->on_detections(target_frame({{"first",.8}}));
    t->pending=TaskManagerNode::Pending::Local;t->local_purpose=TaskManagerNode::LocalPurpose::Approach;t->local_open=true;
    manager->on_detections(target_frame({{"other",.6}}));t->lost_since=Clock::now()-std::chrono::seconds(3);
    manager->on_detections(target_frame({{"other",.6}}));EXPECT_EQ(t->locked_id,"first");
    t->pending=TaskManagerNode::Pending::None;t->local_open=false;t->next_phase=TaskManagerNode::Phase::Align;
    manager->local_finished();EXPECT_LT(Clock::now()-t->lost_since,std::chrono::milliseconds(100));
    manager->on_detections(target_frame({{"other",.8}}));EXPECT_EQ(t->locked_id,"first");
    t->lost_since=Clock::now()-std::chrono::seconds(3);
    manager->on_detections(target_frame({{"other",.8}}));EXPECT_EQ(t->locked_id,"first"); // Still needs new depth.
  }
  std::shared_ptr<D3> depth_frame(const D2 & source,const std::string & id,const Point3 & point)
  {
    auto message=std::make_shared<D3>();message->header=source.header;message->header.frame_id="arm_base";
    vision_msgs::msg::Detection3D detection;detection.header=message->header;detection.id=id;
    vision_msgs::msg::ObjectHypothesisWithPose result;result.hypothesis.class_id="5";
    auto & p=result.pose.pose.position;p.x=point[0];p.y=point[1];p.z=point[2];
    detection.results.push_back(result);message->detections.push_back(detection);return message;
  }
  void locked_depth_pair()
  {
    distance_setup(.25);auto t=manager->active_;t->waiting_point=true;t->candidate={};
    auto old=target_frame({{"first",.6}});manager->on_detections(old);
    manager->on_detections(target_frame({{"other",.6}}));ASSERT_TRUE(t->tracking_lost);
    auto depth=std::make_shared<D3>();depth->header=old->header;depth->header.frame_id="arm_base";
    vision_msgs::msg::Detection3D detection;detection.header=depth->header;detection.id="first";
    vision_msgs::msg::ObjectHypothesisWithPose result;result.hypothesis.class_id="5";
    result.pose.pose.position.x=.36;result.pose.pose.position.y=.01;result.pose.pose.position.z=.10;
    detection.results.push_back(result);depth->detections.push_back(detection);
    manager->on_targets(depth);EXPECT_TRUE(t->waiting_point);EXPECT_EQ(t->target_stamp,0);
    t->lost_since=Clock::now()-std::chrono::seconds(3);
    auto replacement=target_frame({{"other",.6}});manager->on_detections(replacement);
    ASSERT_EQ(t->locked_id,"first"); // Commit only after the matching feasible 3D pair.
    depth->header.stamp=replacement->header.stamp;depth->detections.front().header=depth->header;
    manager->on_targets(depth);EXPECT_EQ(t->phase,TaskManagerNode::Phase::Align);EXPECT_TRUE(t->waiting_point);
    EXPECT_STREQ(t->point_pair_status,"no_matching_id_class");
    depth->detections.front().id="other";manager->on_targets(depth);
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Grasp);EXPECT_NEAR(t->plan.tcp[0],.36,1e-9);
    EXPECT_STREQ(t->point_pair_status,"matched");EXPECT_EQ(t->last_point["id"],"other");
  }
  void candidate_diagnostics()
  {
    tracking_setup();auto t=manager->active_;manager->on_detections(target_frame({{"first",.6}}));
    auto frame=target_frame({{"first",.6},{"",.5},{"class",.5},{"box",.5},{"roi",-.01},{"boundary",.2},{"other",.8}});
    frame->detections[0].results[0].hypothesis.score=.1;
    frame->detections[2].results[0].hypothesis.class_id="wrong";
    frame->detections[3].bbox.size_x=0;
    t->left_marker={rclcpp::Time(frame->header.stamp).nanoseconds(),.2,.3,.25};
    manager->on_detections(frame);auto diagnostic=manager->vision_diagnostics(*t);
    EXPECT_EQ(diagnostic["eligible"],1);EXPECT_EQ(diagnostic["locked_reason"],"score");
    EXPECT_EQ(diagnostic["frame_2d"]["detections"],7);EXPECT_EQ(diagnostic["frame_2d"]["status"],"reacquiring");
    for(const auto key:{"identity","class","score","box","roi","boundary"}) {EXPECT_EQ(diagnostic["rejected"][key],1);}
    EXPECT_EQ(diagnostic["last_valid_candidate"]["id"],"first");EXPECT_TRUE(diagnostic["candidate"].is_null());
    EXPECT_EQ(diagnostic["frame_2d"]["age_samples"],2);
    // Even rejected stale frames contribute to arrival age, without changing target selection.
    auto stale=target_frame({{"other",.8}});stale->header.stamp=manager->now()-rclcpp::Duration::from_seconds(2);
    stale->detections[0].header=stale->header;t->barrier=1;t->candidate.stamp=1;
    manager->on_detections(stale);diagnostic=manager->vision_diagnostics(*t);
    EXPECT_EQ(diagnostic["frame_2d"]["status"],"stale_or_future");
    EXPECT_GT(diagnostic["frame_2d"]["age_max_ms"].get<double>(),1990);EXPECT_EQ(t->locked_id,"first");
  }
  void failure_diagnostics_survive_close()
  {
    tracking_setup();auto t=manager->active_;t->target.fetch->grasp="front";
    manager->on_detections(target_frame({{"first",.6}}));
    manager->fail("fixture framing failure");const auto first=t->failure_snapshot;
    ASSERT_EQ(first["vision"]["candidate"]["id"],"first");
    auto peer=std::make_shared<rclcpp::Node>("diagnostic_yolo_close_peer");
    auto service=peer->create_service<Toggle>("/k1muse/perception/yolo/set_enabled",
      [](Toggle::Request::SharedPtr,Toggle::Response::SharedPtr r){r->success=true;});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(peer);executor.add_node(manager);
    const auto until=[&](const std::function<bool()> & condition) {
        const auto end=Clock::now()+std::chrono::seconds(3);
        while(Clock::now()<end) {executor.spin_some();if(condition()) {return true;}
          std::this_thread::sleep_for(std::chrono::milliseconds(1));}return condition();
      };
    ASSERT_TRUE(until([&]{return manager->yolo_->service_is_ready();}));bool closed=false;
    manager->toggle_yolo(false,[&]{closed=true;});ASSERT_TRUE(until([&]{return closed;}));
    EXPECT_FALSE(t->candidate.valid);EXPECT_TRUE(t->candidates.empty());EXPECT_FALSE(t->targets);
    manager->fail("later cleanup failure");EXPECT_EQ(t->failure_snapshot,first);
    const auto state=manager->inspect();EXPECT_EQ(state["failure_snapshot"],first);
    EXPECT_EQ(state["vision"]["last_valid_candidate"]["id"],"first");
    EXPECT_FALSE(t->yolo_maybe);
  }
  void distance_setup(double depth)
  {
    vision_setup(true);map_transform();manager->on_camera_info(camera_info());manager->cancel_deadline();
    auto t=manager->active_;t->phase=TaskManagerNode::Phase::Align;t->pending=TaskManagerNode::Pending::None;
    t->yolo_maybe=true;t->waiting_permit=false;t->waiting_point=false;
    t->target.fetch->grasp="front";t->surface={depth+.11,.01,.10};t->target_stamp=manager->now().nanoseconds();
    t->candidate={t->target_stamp,"item",t->image_frame,"5",.55,.9,true};
    manager->config_.approach.enabled=true;
    t->initial_shelf_clearance=.42;t->approach_limit=.30;
    // Isolate XY alignment; lift alignment is covered by its own behavior.
    auto & p=manager->config_.front;p.surface_to_tcp={0,0,0};p.align_lift=false;p.calibrated=true;p.minimum={.099,-.3,-.105};p.maximum={.365,.3,.44};
    p.poses["ready"]={.24,0,.18,p.roll,p.pitch};p.poses["carry"]=p.poses["ready"];
    // Synthetic inverse of camera->arm: optical Z = arm X - 0.11m.
    geometry_msgs::msg::Transform transform;transform.rotation.x=-.5;transform.rotation.y=.5;
    transform.rotation.z=-.5;transform.rotation.w=-.5;transform.translation.z=-.11;t->camera_from_arm=transform;
  }
  void top_height_before_closing_distance()
  {
    distance_setup(.328);auto t=manager->active_;t->target.fetch->grasp="top";
    manager->config_.grasp_mode="top";
    manager->config_.top.surface_to_tcp={.025,0,0};
    manager->config_.top.preferred_tcp={.310,0,-.040};
    t->surface={.437894,.038857,.088516};t->target_stamp=manager->now().nanoseconds();
    const double expected=manager->lift_status_->current_z+.088516+.040;
    auto peer=std::make_shared<rclcpp::Node>("top_height_peer");
    std::shared_ptr<rclcpp_action::ServerGoalHandle<Lift>> lift_goal;
    auto lift=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[&](auto h){lift_goal=h;});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(peer);executor.add_node(manager);
    auto until=[&](const std::function<bool()> & condition) {
      const auto end=Clock::now()+std::chrono::seconds(3);
      while(Clock::now()<end) {executor.spin_some();if(condition()) {return true;}
        std::this_thread::sleep_for(std::chrono::milliseconds(1));}return condition();
    };
    ASSERT_TRUE(until([&]{return manager->lift_client_->action_server_is_ready();}));
    manager->align_or_plan();
    ASSERT_TRUE(until([&]{return bool(lift_goal);})) << t->error;
    EXPECT_EQ(lift_goal->get_goal()->command,Lift::Goal::MOVE_Z);
    EXPECT_NEAR(lift_goal->get_goal()->target_z_m,expected,1e-6);
    EXPECT_EQ(t->pending,TaskManagerNode::Pending::Lift);
    EXPECT_EQ(t->next_phase,TaskManagerNode::Phase::Align);
    EXPECT_EQ(t->approach_steps,0u);EXPECT_FALSE(t->local_open);
  }
  void batch_settlement_debits_each_source_and_keeps_global_slots()
  {
    distance_setup(.25);auto t=manager->active_;
    t->target.shelf_id="A";t->target.layer=1;t->target.drug="酒精";t->drug="酒精";
    t->fetch_lines[0].target=t->target;t->fetch_lines[0].result.drug_name=t->drug;
    t->fetch_lines[0].result.planned_quantity=2;
    TaskManagerNode::FetchLine other;other.target=t->target;other.target.layer=2;
    other.target.drug="感冒灵颗粒";other.result.drug_name=other.target.drug;other.result.planned_quantity=1;
    t->fetch_lines.push_back(other);t->planned_quantity=3;t->requested_quantity=3;
    manager->holding_=manager->left_holding_=manager->right_holding_=TaskManagerNode::Holding::Empty;
    const auto env=std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    std::string dir=std::string(env?env:"/tmp")+"/batch-settlement-XXXXXX";ASSERT_TRUE(mkdtemp(dir.data()));
    WarehouseTable table;table.map_id="test";table.revision=1;table.targets={t->target,other.target};
    manager->inventory_.load_inventory(dir+"/warehouse.json",table);
    manager->inventory_.set_inventory_quantity("A",1,"酒精",2);
    manager->inventory_.set_inventory_quantity("A",2,"感冒灵颗粒",1);
    t->arm_goal.command=ArmGoal::PLACE_LEFT;manager->complete_fetch_item();
    t->arm_goal.command=ArmGoal::PLACE_RIGHT;manager->complete_fetch_item();
    EXPECT_EQ(t->fetched_quantity,2);EXPECT_EQ(t->fetch_lines[0].result.fetched_quantity,2);
    EXPECT_EQ(manager->inventory_.effective_quantity(t->target),0);
    manager->select_fetch_target(*t,1);
    t->arm_goal.command=ArmGoal::MOVE_POSE;manager->complete_fetch_item();
    EXPECT_EQ(t->fetched_quantity,3);EXPECT_EQ(t->fetch_lines[1].result.fetched_quantity,1);
    EXPECT_EQ(manager->inventory_.effective_quantity(t->target),0);
    EXPECT_EQ(manager->cargo_drugs_[0],"感冒灵颗粒");
    EXPECT_EQ(manager->cargo_drugs_[1],"酒精");EXPECT_EQ(manager->cargo_drugs_[2],"酒精");
    std::filesystem::remove_all(dir);
  }
  void switch_layer_without_losing_cargo()
  {
    distance_setup(.25);auto t=manager->active_;
    t->target.shelf_id="A";t->fetch_lines[0].target=t->target;
    auto next=t->target;next.drug="感冒灵颗粒";next.layer=2;
    next.observation_pose->x_m+=.10;
    TaskManagerNode::FetchLine line;line.target=next;line.result.drug_name=next.drug;
    line.result.planned_quantity=1;t->fetch_lines.push_back(line);
    t->fetched_quantity=2;t->planned_quantity=3;t->search_ready=true;t->align_attempts=8;
    t->approach_steps=8;t->grip_attempts=1;t->locked_id="old";t->right_reached=true;
    t->shelf_odom_x=1;t->shelf_odom_y=2;t->inward_x=1;t->inward_y=0;
    t->target.observation_pose->yaw_rad=0;
    manager->cargo_drugs_={"","酒精","酒精"};
    const auto frame=t->image_frame;
    EXPECT_TRUE(manager->select_fetch_target(*t,1));
    EXPECT_EQ(t->drug,"感冒灵颗粒");EXPECT_EQ(t->fetched_quantity,2);EXPECT_EQ(t->planned_quantity,3);
    EXPECT_EQ(t->align_attempts,0u);EXPECT_EQ(t->approach_steps,0u);EXPECT_EQ(t->grip_attempts,0u);
    EXPECT_TRUE(t->locked_id.empty());EXPECT_FALSE(t->right_reached);EXPECT_EQ(t->target_stamp,0);
    EXPECT_NEAR(t->shelf_odom_x,1.1,1e-8);EXPECT_EQ(t->image_frame,frame);
    EXPECT_EQ(manager->cargo_drugs_[2],"酒精");EXPECT_TRUE(t->camera_from_arm);
    t->fetch_lines[0].target.shelf_id="B";
    EXPECT_FALSE(manager->select_fetch_target(*t,0));
    EXPECT_FALSE(t->search_ready);EXPECT_TRUE(t->image_frame.empty());EXPECT_FALSE(t->camera_from_arm);
    EXPECT_EQ(t->fetched_quantity,2);EXPECT_EQ(manager->cargo_drugs_[1],"酒精");
  }
  void front_transport_settlement(unsigned planned, bool cancel_at_carry=false, bool pause_at_carry=false)
  {
    distance_setup(.25);auto t=manager->active_;t->target.fetch->grasp="front";
    t->target.shelf_id="A";t->target.layer=1;t->target.drug="酒精";
    t->requested_quantity=planned;t->planned_quantity=planned;
    t->drug=t->target.drug;t->fetch_lines[0].target=t->target;
    t->fetch_lines[0].result.drug_name=t->drug;t->fetch_lines[0].result.planned_quantity=planned;
    manager->holding_=manager->left_holding_=manager->right_holding_=TaskManagerNode::Holding::Empty;
    const auto env=std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    std::string dir=std::string(env?env:"/tmp")+"/front-transport-XXXXXX";ASSERT_TRUE(mkdtemp(dir.data()));
    WarehouseTable table;table.map_id="test";table.revision=1;table.targets={t->target};
    manager->inventory_.load_inventory(dir+"/warehouse.json",table);
    manager->inventory_.set_inventory_quantity("A",1,"酒精",3);
    const unsigned actual=cancel_at_carry?1:planned;
    for(unsigned i=0;i<actual;++i) {
      const bool hand=i+1==planned;
      t->phase=TaskManagerNode::Phase::Align;t->pending=TaskManagerNode::Pending::None;
      t->target_stamp=manager->now().nanoseconds();
      manager->align_or_plan();
      ASSERT_EQ(t->phase,TaskManagerNode::Phase::Grasp)<<t->error;
      ASSERT_EQ(t->plan.pick.size(),1u);
      const auto & goal=t->plan.pick.front().goal;
      EXPECT_EQ(goal.command,hand?ArmGoal::FRONT_PICK_HOLD:
        i==0?ArmGoal::FRONT_PICK_PLACE_LEFT:ArmGoal::FRONT_PICK_PLACE_RIGHT);
      t->arm_goal=goal;
      t->cancel=cancel_at_carry;t->one_step=pause_at_carry;
      t->pending=TaskManagerNode::Pending::ArmStatus;t->hardware_result=true;
      t->sent_stamp=manager->now().nanoseconds();manager->motion_inhibited_=true;
      auto arm=std::make_shared<ArmStatus>(*manager->arm_status_);
      arm->header.stamp=manager->now();manager->arm_status_=arm;
      manager->check_hardware();
      EXPECT_EQ(t->fetched_quantity,i+1);EXPECT_EQ(manager->inventory_.effective_quantity(t->target),2-int(i));
    }
    using Holding=TaskManagerNode::Holding;
    EXPECT_EQ(manager->holding_,actual==planned?Holding::Confirmed:Holding::Empty);
    if(pause_at_carry) {EXPECT_TRUE(t->pause_requested);}
    EXPECT_EQ(manager->left_holding_,planned>=2?Holding::Confirmed:Holding::Empty);
    EXPECT_EQ(manager->right_holding_,actual==3?Holding::Confirmed:Holding::Empty);
    std::filesystem::remove_all(dir);
  }
  void top_cycle(unsigned planned, bool unknown_stock, unsigned actual=0)
  {
    distance_setup(.175);auto t=manager->active_;t->target.fetch->grasp="top";
    t->target.shelf_id="A";t->target.layer=1;t->target.drug="酒精";
    t->requested_quantity=3;t->planned_quantity=planned;
    t->drug=t->target.drug;t->fetch_lines[0].target=t->target;
    t->fetch_lines[0].result.drug_name=t->drug;t->fetch_lines[0].result.planned_quantity=planned;
    manager->config_.grasp_mode="top";
    manager->config_.top.surface_to_tcp={.025,0,0};
    manager->config_.top.preferred_tcp={.310,0,-.040};
    manager->holding_=manager->left_holding_=manager->right_holding_=TaskManagerNode::Holding::Empty;
    const auto env=std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    std::string pattern=std::string(env?env:"/tmp")+"/multi-fetch-XXXXXX";
    ASSERT_TRUE(mkdtemp(pattern.data()));
    WarehouseTable table;table.map_id="test";table.revision=1;table.targets={t->target};
    manager->inventory_.load_inventory(pattern+"/warehouse.json",table);
    if(!unknown_stock) {manager->inventory_.set_inventory_quantity("A",1,"酒精",3);}
    if(actual==0) {actual=planned;}
    for(unsigned i=0;i<actual;++i) {
      t->surface={.285,0,-.040};t->target_stamp=manager->now().nanoseconds();
      t->phase=TaskManagerNode::Phase::Align;t->pending=TaskManagerNode::Pending::None;
      manager->align_or_plan();ASSERT_EQ(t->phase,TaskManagerNode::Phase::Grasp)<<t->error;
      ASSERT_EQ(t->plan.pick.size(),1u);
      const auto goal=t->plan.pick.front().goal;
      EXPECT_EQ(goal.command,i+1==planned?ArmGoal::TOP_PICK_HOLD:i==0?ArmGoal::TOP_PICK_PLACE_LEFT:ArmGoal::TOP_PICK_PLACE_RIGHT);
      EXPECT_NEAR(goal.x,.310,1e-6);EXPECT_NEAR(goal.expected_lift_z_m,manager->lift_status_->current_z,1e-6);
      t->arm_goal=goal;t->pending=TaskManagerNode::Pending::ArmStatus;t->hardware_result=true;
      t->sent_stamp=manager->now().nanoseconds();manager->motion_inhibited_=true;
      // A real result alone still waits for post-command idle feedback.
      manager->check_hardware();EXPECT_EQ(t->fetched_quantity,i);
      auto arm_status=std::make_shared<ArmStatus>(*manager->arm_status_);arm_status->header.stamp=manager->now();manager->arm_status_=arm_status;
      if(i+1==planned) {t->cancel=true;} // Even a canceled terminal item must settle first.
      manager->check_hardware();EXPECT_EQ(t->fetched_quantity,i+1);EXPECT_FALSE(manager->motion_inhibited_);
      manager->check_hardware();EXPECT_EQ(t->fetched_quantity,i+1); // No duplicate settlement.
      const auto stock=manager->inventory_.effective_quantity(t->target);
      if(unknown_stock) {EXPECT_FALSE(stock);} else {ASSERT_TRUE(stock);EXPECT_EQ(*stock,2-int(i));}
      if(i+1<planned) {EXPECT_EQ(t->phase,TaskManagerNode::Phase::Lift);EXPECT_TRUE(t->locked_id.empty());}
    }
    if(actual<planned) {
      manager->begin_fetch_return();EXPECT_EQ(t->phase,TaskManagerNode::Phase::Withdraw);
      EXPECT_EQ(t->fetched_quantity,actual);
    }
    EXPECT_EQ(manager->holding_,actual==planned?TaskManagerNode::Holding::Confirmed:TaskManagerNode::Holding::Empty);
    EXPECT_EQ(manager->left_holding_,planned>=2?TaskManagerNode::Holding::Confirmed:TaskManagerNode::Holding::Empty);
    EXPECT_EQ(manager->right_holding_,planned==3 && actual>=2?TaskManagerNode::Holding::Confirmed:TaskManagerNode::Holding::Empty);
    std::filesystem::remove_all(pattern);
  }
  void distance_in_range()
  {
    distance_setup(.25);auto t=manager->active_;manager->align_or_plan();
    ASSERT_TRUE(t->camera_distance);EXPECT_NEAR(*t->camera_distance,.25,1e-9);
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Grasp);EXPECT_NEAR(t->plan.tcp[0],.36,1e-9);
    EXPECT_EQ(t->approach_steps,0u);EXPECT_FALSE(t->local_open);
  }
  void depth_pair_without_pixel_alignment()
  {
    distance_setup(.25);auto t=manager->active_;t->waiting_point=true;
    auto frame=target_frame({{"item",.20}});
    t->barrier=rclcpp::Time(frame->header.stamp).nanoseconds();
    manager->on_detections(frame);EXPECT_TRUE(t->candidates.empty());
    frame=target_frame({{"item",.20}});manager->on_detections(frame);
    ASSERT_EQ(t->candidates.size(),1u);EXPECT_NEAR(t->candidates.back().q,.20,1e-9);
    auto depth=std::make_shared<D3>();depth->header=frame->header;depth->header.frame_id="arm_base";
    vision_msgs::msg::Detection3D box;box.header=depth->header;box.id="item";
    vision_msgs::msg::ObjectHypothesisWithPose point;point.hypothesis.class_id="5";
    point.pose.pose.position.x=.36;point.pose.pose.position.y=.01;point.pose.pose.position.z=.10;
    box.results.push_back(point);depth->detections.push_back(box);
    manager->on_targets(depth);
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Grasp);EXPECT_EQ(t->approach_steps,0u);
    EXPECT_STREQ(t->point_pair_status,"matched");
  }
  void depth_acceptance_band(double distance,double lateral)
  {
    distance_setup(distance);auto t=manager->active_;t->surface[1]=-lateral;
    manager->config_.front.maximum[0]=.5;
    TaskManagerNode::DepthAlignment a;std::string error;
    ASSERT_TRUE(manager->depth_alignment(t->surface,a,error))<<error;
    EXPECT_EQ(a.dx,0);EXPECT_EQ(a.dy,0);
    EXPECT_NEAR(a.lateral,lateral,1e-9);
  }
  void distance_staged_motion(bool inside_depth_band=false, bool lateral=false, bool left=false,
    bool automatic_lift=false)
  {
    distance_setup(inside_depth_band?.2666:.40);auto t=manager->active_;
    if(automatic_lift) {manager->config_.front.align_lift=true;t->surface[2]=.60;}
    const double expected_step=inside_depth_band?.0416:.15;
    if(lateral) {t->surface[0]=.70;t->surface[1]=left?.08:-.08;}
    auto peer=std::make_shared<rclcpp::Node>("depth_approach_peer");
    auto gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [this](Control::Request::SharedPtr,Control::Response::SharedPtr r){
        r->accepted=true;
        r->result=Json{{"stopped",true},{"odom_stamp_ns",rclcpp::Time(manager->odom_->header.stamp).nanoseconds()}}.dump();
      });
    geometry_msgs::msg::TwistStamped command;unsigned received=0;
    auto sub=peer->create_subscription<geometry_msgs::msg::TwistStamped>("/k1muse/task/cmd_vel",1,
      [&](geometry_msgs::msg::TwistStamped::ConstSharedPtr m){command=*m;++received;});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(manager);executor.add_node(peer);
    const auto until=[&](const std::function<bool()> & condition) {
        const auto end=Clock::now()+std::chrono::seconds(3);
        while(Clock::now()<end) {executor.spin_some();if(condition()) {return true;}
          std::this_thread::sleep_for(std::chrono::milliseconds(1));}return condition();
      };
    ASSERT_TRUE(until([&]{return manager->gate_->service_is_ready() && manager->local_pub_->get_subscription_count()>0;}));
    auto arm=std::make_shared<ArmStatus>(*manager->arm_status_);arm->header.stamp=manager->now();manager->arm_status_=arm;
    auto lift=std::make_shared<LiftStatus>(*manager->lift_status_);lift->header=arm->header;manager->lift_status_=lift;
    auto odom=std::make_shared<Odom>(*manager->odom_);odom->header.stamp=arm->header.stamp;manager->odom_=odom;
    t->target_stamp=manager->now().nanoseconds();t->candidate.stamp=t->target_stamp;
    manager->align_or_plan();ASSERT_TRUE(until([&]{return t->pending==TaskManagerNode::Pending::Local;}));
    if(lateral) {
      EXPECT_FALSE(t->adjust.origin);
      EXPECT_EQ(t->approach_steps,0u);
      EXPECT_NEAR((t->move_x-1)*t->inward_x+(t->move_y-2)*t->inward_y,0,1e-9);
      EXPECT_NEAR((t->move_x-1)*t->right_x+(t->move_y-2)*t->right_y,left?-.08:.08,1e-9);
      odom->pose.pose.position.x=t->move_x;odom->pose.pose.position.y=t->move_y;
      odom->header.stamp=manager->now();chassis_idle();manager->local_tick();
      ASSERT_TRUE(until([&]{return !t->local_open && t->pending==TaskManagerNode::Pending::None && t->waiting_point;}));
      EXPECT_FALSE(t->adjust.origin);
      t->surface[0]=.51;t->surface[1]=0;
      t->target_stamp=manager->now().nanoseconds();
      manager->align_or_plan();
      ASSERT_TRUE(until([&]{return t->pending==TaskManagerNode::Pending::Local;}));
    }
    EXPECT_EQ(t->local_purpose,TaskManagerNode::LocalPurpose::Approach);EXPECT_EQ(t->approach_steps,1u);
    EXPECT_EQ(t->align_attempts,0u);
    ASSERT_TRUE(t->adjust.origin);
    const auto origin=*t->adjust.origin;
    EXPECT_NEAR(origin.x,odom->pose.pose.position.x,1e-9);
    EXPECT_NEAR(origin.y,odom->pose.pose.position.y,1e-9);
    EXPECT_NEAR((t->move_x-origin.x)*t->inward_x+(t->move_y-origin.y)*t->inward_y,expected_step,1e-9);
    EXPECT_NEAR((t->move_x-origin.x)*t->right_x+(t->move_y-origin.y)*t->right_y,0,1e-9);
    auto before=received;t->candidate.stamp=1;manager->local_tick();ASSERT_TRUE(until([&]{return received>before;}));
    EXPECT_GT(command.twist.linear.x,0); // Measured approach no longer waits on YOLO frames.
    before=received;t->candidate.stamp=manager->now().nanoseconds();manager->local_tick();
    ASSERT_TRUE(until([&]{return received>before;}));EXPECT_GT(command.twist.linear.x,0);
    // At 16 mm the chassis is still outside the 15 mm stop band.
    odom->pose.pose.position.x=t->move_x-.016*t->inward_x;
    odom->pose.pose.position.y=t->move_y-.016*t->inward_y;
    before=received;manager->local_tick();ASSERT_TRUE(until([&]{return received>before;}));
    EXPECT_NEAR(std::hypot(command.twist.linear.x,command.twist.linear.y),.02,1e-9);
    // Completion must stop/reobserve and preserve the closer line for framing.
    odom->pose.pose.position.x=t->move_x;odom->pose.pose.position.y=t->move_y;
    odom->header.stamp=manager->now();chassis_idle();manager->local_tick();
    ASSERT_TRUE(until([&]{return !t->local_open && t->pending==TaskManagerNode::Pending::None && t->waiting_point;}));
    EXPECT_NEAR(t->inward_offset,expected_step,1e-9);
    EXPECT_TRUE(t->waiting_point);EXPECT_FALSE(t->candidate.valid);EXPECT_GT(t->barrier,0);
    if(automatic_lift) {return;}
    if(inside_depth_band || lateral) {
      if(lateral) {
        EXPECT_NEAR(t->search_offset,left?-.08:.08,1e-9);
        // The post-stop Align tick must keep accepting depth to the left of zero.
        t->candidate={manager->now().nanoseconds(),"item",t->image_frame,"5",.20,.9,true};
        manager->local_tick();EXPECT_TRUE(t->error.empty());EXPECT_TRUE(t->waiting_point);
        t->phase=TaskManagerNode::Phase::Grasp;
        t->prescription_order="simulated-fetch";
        t->arm_goal.command=ArmGoal::FRONT_PICK_HOLD;
        t->planned_quantity=1;t->fetch_lines[0].result.planned_quantity=1;
        t->pending=TaskManagerNode::Pending::ArmStatus;t->hardware_result=true;
        manager->hardware_done();
        EXPECT_EQ(t->fetched_quantity,1u);
        ASSERT_TRUE(t->adjust.returning);
        ASSERT_TRUE(until([&]{return t->pending==TaskManagerNode::Pending::Local;}))<<t->error;
        EXPECT_NEAR(t->move_x,origin.x,1e-9);
        EXPECT_NEAR(t->move_y,origin.y,1e-9);
      }
      return;
    }
    // A stopped measurement below 20cm corrects backwards within the configured corridor.
    t->surface={.30,.01,.10};t->target_stamp=manager->now().nanoseconds();
    const double stopped_x=odom->pose.pose.position.x,stopped_y=odom->pose.pose.position.y;
    manager->align_or_plan();ASSERT_TRUE(until([&]{return t->pending==TaskManagerNode::Pending::Local;}));
    EXPECT_NEAR((t->move_x-stopped_x)*t->inward_x+(t->move_y-stopped_y)*t->inward_y,-.05,1e-9);
    EXPECT_EQ(t->approach_steps,2u);
    odom->pose.pose.position.x=t->move_x;odom->pose.pose.position.y=t->move_y;
    odom->header.stamp=manager->now();chassis_idle();manager->local_tick();
    ASSERT_TRUE(until([&]{return !t->local_open && t->pending==TaskManagerNode::Pending::None && t->waiting_point;}));
    EXPECT_NEAR(t->inward_offset,.10,1e-9);
    t->waiting_point=false;t->local_open=true;t->pending=TaskManagerNode::Pending::Local;
    t->local_purpose=TaskManagerNode::LocalPurpose::Search;t->candidate={manager->now().nanoseconds(),"item",t->image_frame,"5",.8,.9,true};
    before=received;manager->local_tick();ASSERT_TRUE(until([&]{return received>before;}));
    EXPECT_NEAR(command.twist.linear.x,0,1e-9);EXPECT_DOUBLE_EQ(command.twist.linear.y,0);
  }
  void distance_cache()
  {
    vision_setup(true);manager->config_.approach.enabled=true;manager->config_.geometry.camera_xy=std::array<double,2>{.14,0};
    auto t=manager->active_;t->target.observation_pose=WarehousePose{0,0,0};
    map_transform();geometry_msgs::msg::TransformStamped transform;transform.header.frame_id="camera_color_optical_frame";
    transform.child_frame_id="arm_base";transform.transform.rotation.w=1;transform.transform.translation.z=-.11;
    ASSERT_TRUE(manager->tf_buffer_->setTransform(transform,"test",true));manager->on_camera_info(camera_info());
    ASSERT_TRUE(t->search_ready);ASSERT_TRUE(t->camera_from_arm);EXPECT_FALSE(manager->tf_buffer_);
    EXPECT_NEAR(t->initial_shelf_clearance,.30,1e-9);EXPECT_NEAR(t->approach_limit,.18,1e-9);
  }
  void distance_wrong_height()
  {
    distance_setup(.40);auto t=manager->active_;t->surface[2]=.60;manager->align_or_plan();
    EXPECT_NE(t->error.find("contact/approach outside grasp region"),std::string::npos);
    EXPECT_EQ(t->approach_steps,0u);EXPECT_FALSE(t->local_open);
  }
  void retreat_from_initial_observation()
  {
    distance_setup(.198);auto t=manager->active_;
    TaskManagerNode::DepthAlignment alignment;std::string error;
    ASSERT_TRUE(manager->depth_alignment(t->surface,alignment,error))<<error;
    const double inward=alignment.dx*t->inward_x+alignment.dy*t->inward_y;
    EXPECT_NEAR(inward,-.052,1e-9);
    auto odom=std::make_shared<Odom>(*manager->odom_);
    t->move_x=odom->pose.pose.position.x+alignment.dx;
    t->move_y=odom->pose.pose.position.y+alignment.dy;t->move_yaw=t->shelf_yaw;
    odom->pose.pose.position.x+=alignment.dx/2;odom->pose.pose.position.y+=alignment.dy/2;
    odom->header.stamp=manager->now();manager->odom_=odom;
    t->previous_x=odom->pose.pose.position.x;t->previous_y=odom->pose.pose.position.y;t->previous_yaw=t->shelf_yaw;
    t->local_open=true;t->pending=TaskManagerNode::Pending::Local;t->local_purpose=TaskManagerNode::LocalPurpose::Approach;
    manager->local_tick();EXPECT_TRUE(t->error.empty());EXPECT_TRUE(t->local_open);
    // The retreat bound is absolute from arrival, not a new allowance on each observation.
    odom->pose.pose.position.x=t->shelf_odom_x-manager->config_.approach.max_travel*t->inward_x;
    odom->pose.pose.position.y=t->shelf_odom_y-manager->config_.approach.max_travel*t->inward_y;
    alignment={};error.clear();
    EXPECT_FALSE(manager->depth_alignment(t->surface,alignment,error));
    EXPECT_NE(error.find("forward_clearance/travel"),std::string::npos);
  }
  void delivery_failure_is_terminal_before_unload()
  {
    manager->config_.delivery.enabled=true;auto t=manager->active_;t->fetched_quantity=1;
    EXPECT_STREQ(manager->delivery_status(*t),"pending");
    t->error="YOLO control unavailable";EXPECT_STREQ(manager->delivery_status(*t),"failed");
    t->error.clear();t->cancel=true;EXPECT_STREQ(manager->delivery_status(*t),"canceled");
    t->cancel=false;t->fetched_quantity=0;t->phase=TaskManagerNode::Phase::Finish;
    EXPECT_STREQ(manager->delivery_status(*t),"skipped");
  }
  void distance_reject(bool clearance=false)
  {
    distance_setup(.50);auto t=manager->active_;
    if(clearance) {t->approach_limit=.001;}
    else {t->approach_limit=0;t->approach_steps=20;}
    manager->align_or_plan();
    EXPECT_NE(t->error.find("depth alignment blocked:"),std::string::npos);
    EXPECT_FALSE(t->local_open);EXPECT_EQ(t->phase,TaskManagerNode::Phase::Align);
  }
  void navigation_heading_uses_configured_shelf()
  {
    vision_setup(true);map_transform();
    auto odom=std::make_shared<Odom>(*manager->odom_);
    odom->pose.pose.orientation.z=std::sin(.42);odom->pose.pose.orientation.w=std::cos(.42);
    manager->odom_=odom;manager->on_camera_info(camera_info());auto t=manager->active_;
    ASSERT_TRUE(t->search_ready);EXPECT_NEAR(t->shelf_yaw,.7,1e-9);
    EXPECT_NEAR(std::atan2(t->inward_y,t->inward_x),t->shelf_yaw,1e-9);
    EXPECT_NEAR(t->search_offset,0,1e-9); // Camera lever-arm rotation is not chassis translation.
  }
  void first_visible_box_waits_for_heading(bool xy_enabled)
  {
    distance_setup(.25);auto t=manager->active_;manager->config_.approach.enabled=xy_enabled;
    auto peer=std::make_shared<rclcpp::Node>("heading_alignment_peer");
    auto gate=peer->create_service<Control>("/k1muse/web/navigation/control",
      [this](Control::Request::SharedPtr,Control::Response::SharedPtr r){
        r->accepted=true;
        r->result=Json{{"stopped",true},{"odom_stamp_ns",rclcpp::Time(manager->odom_->header.stamp).nanoseconds()}}.dump();
      });
    geometry_msgs::msg::TwistStamped command;unsigned received=0;
    auto sub=peer->create_subscription<geometry_msgs::msg::TwistStamped>("/k1muse/task/cmd_vel",1,
      [&](geometry_msgs::msg::TwistStamped::ConstSharedPtr m){command=*m;++received;});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(peer);executor.add_node(manager);
    const auto until=[&](const std::function<bool()> & condition) {
      const auto end=Clock::now()+std::chrono::seconds(3);
      while(Clock::now()<end) {executor.spin_some();if(condition()) {return true;}
        std::this_thread::sleep_for(std::chrono::milliseconds(1));}return condition();
    };
    ASSERT_TRUE(until([&]{return manager->gate_->service_is_ready() && manager->local_pub_->get_subscription_count()>0;}));
    auto arm=std::make_shared<ArmStatus>(*manager->arm_status_);arm->header.stamp=manager->now();manager->arm_status_=arm;
    auto lift=std::make_shared<LiftStatus>(*manager->lift_status_);lift->header=arm->header;manager->lift_status_=lift;
    auto odom=std::make_shared<Odom>(*manager->odom_);odom->header.stamp=arm->header.stamp;
    odom->pose.pose.orientation.z=std::sin(.42);odom->pose.pose.orientation.w=std::cos(.42);manager->odom_=odom;
    t->target_stamp=manager->now().nanoseconds();manager->align_or_plan();
    ASSERT_TRUE(until([&]{return t->pending==TaskManagerNode::Pending::Local && received>0;}))<<t->error;
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Align);EXPECT_NEAR(t->move_yaw,.7,1e-9);
    EXPECT_NEAR(t->move_x,1,1e-9);EXPECT_NEAR(t->move_y,2,1e-9);
    EXPECT_LT(command.twist.angular.z,0);EXPECT_EQ(t->approach_steps,0u);EXPECT_EQ(t->target_stamp,0);
    odom->pose.pose.orientation.z=std::sin(.35);odom->pose.pose.orientation.w=std::cos(.35);
    odom->header.stamp=manager->now();chassis_idle();manager->local_tick();
    ASSERT_TRUE(until([&]{return !t->local_open && t->pending==TaskManagerNode::Pending::None;}));
    EXPECT_TRUE(t->waiting_point);EXPECT_EQ(t->phase,TaskManagerNode::Phase::Align);
    t->target_stamp=manager->now().nanoseconds();manager->align_or_plan();
    EXPECT_EQ(t->phase,TaskManagerNode::Phase::Grasp)<<t->error;
  }
  void navigation_offset_uses_shelf_origin(bool left)
  {
    vision_setup(true);map_transform();auto t=manager->active_;
    auto odom=std::make_shared<Odom>(*manager->odom_);const double offset=left?-.08:.08;
    odom->pose.pose.position.x+=offset*std::sin(.7);odom->pose.pose.position.y-=offset*std::cos(.7);
    manager->odom_=odom;manager->on_camera_info(camera_info());ASSERT_TRUE(t->search_ready);
    EXPECT_NEAR(t->search_offset,offset,1e-9);EXPECT_NEAR(t->search_start_offset,std::min(0.0,offset),1e-9);
    const double inward=(odom->pose.pose.position.x-t->shelf_odom_x)*t->inward_x+
      (odom->pose.pose.position.y-t->shelf_odom_y)*t->inward_y;
    EXPECT_NEAR(inward,0,1e-9);EXPECT_NEAR(t->right_limit_m,.25,1e-9);
  }
  void roi_accepts_center_without_whole_box()
  {
    tracking_setup();auto t=manager->active_;t->target.fetch->roi=std::array<double,4>{.3,.2,.7,.8};
    manager->on_detections(target_frame({{"edge",.301}}));EXPECT_EQ(t->locked_id,"edge");
    manager->on_detections(target_frame({{"edge",.299}}));EXPECT_TRUE(t->tracking_lost);
    EXPECT_STREQ(t->candidate_summary.locked_reason,"roi");
  }
  void executable_step_and_no_count_gate()
  {
    distance_setup(.256);auto t=manager->active_;t->surface[0]=.366;t->approach_steps=20;
    TaskManagerNode::DepthAlignment alignment;std::string error;
    ASSERT_TRUE(manager->depth_alignment(t->surface,alignment,error))<<error;
    EXPECT_GE(std::hypot(alignment.dx,alignment.dy),.01-1e-9);EXPECT_LE(std::hypot(alignment.dx,alignment.dy),.05);
    // The same tiny excess is accepted only in automatic/full-IK mode.
    manager->config_.front.align_lift=true;t->surface[0]=.365071589;
    alignment={};ASSERT_TRUE(manager->depth_alignment(t->surface,alignment,error))<<error;
    EXPECT_DOUBLE_EQ(alignment.dx,0);EXPECT_DOUBLE_EQ(alignment.dy,0);
  }
  void replacement_must_fit_remaining_corridor()
  {
    distance_setup(.25);auto t=manager->active_;t->waiting_point=true;t->candidate={};
    manager->on_detections(target_frame({{"first",.6}}));
    manager->on_detections(target_frame({{"blocked",.4},{"reachable",.7}}));
    t->lost_since=Clock::now()-std::chrono::seconds(3);
    auto odom=std::make_shared<Odom>(*manager->odom_);
    odom->pose.pose.position.x+=.25*t->right_x;odom->pose.pose.position.y+=.25*t->right_y;manager->odom_=odom;
    auto frame=target_frame({{"blocked",.4},{"reachable",.7}});manager->on_detections(frame);
    auto depth=depth_frame(*frame,"blocked",{.36,-.15,.10});manager->on_targets(depth);
    EXPECT_EQ(t->locked_id,"first");EXPECT_TRUE(t->error.empty());
    EXPECT_STREQ(t->point_pair_status,"replacement_outside_alignment_range");
    auto latest=target_frame({{"blocked",.4},{"reachable",.7}});manager->on_detections(latest);
    auto possible=depth_frame(*frame,"reachable",{.36,.01,.10});depth->detections.push_back(possible->detections[0]);
    manager->on_targets(depth);EXPECT_EQ(t->locked_id,"reachable");EXPECT_EQ(t->phase,TaskManagerNode::Phase::Grasp);
    EXPECT_EQ(t->candidate.stamp,rclcpp::Time(latest->header.stamp).nanoseconds());
  }
  std::shared_ptr<TaskManagerNode> manager;
};

TEST_F(FetchBoundaryTest, NavigationRightErrorConsumesActualShelfWidth) {navigation_offset_uses_shelf_origin(false);}
TEST_F(FetchBoundaryTest, ArrivalYawErrorDoesNotBecomeTheSearchHeading) {navigation_heading_uses_configured_shelf();}
TEST_F(FetchBoundaryTest, EarlyVisibleBoxCorrectsYawAndRemeasuresBeforeGrasp) {first_visible_box_waits_for_heading(true);}
TEST_F(FetchBoundaryTest, HeadingCorrectionAlsoWorksWithoutDepthXYMode) {first_visible_box_waits_for_heading(false);}
TEST_F(FetchBoundaryTest, MedicineSwitchClearsVisionAndBudgetsButRetainsCargo) {switch_layer_without_losing_cargo();}
TEST_F(FetchBoundaryTest, BatchItemsDebitTheirLayerAndShareThreeTransportSlots) {batch_settlement_debits_each_source_and_keeps_global_slots();}
TEST_F(FetchBoundaryTest, NavigationLeftErrorAllowsOnlyRightwardLeadIn) {navigation_offset_uses_shelf_origin(true);}
TEST_F(FetchBoundaryTest, RoiTestsCenterAndPreservesLockedEdgeBox) {roi_accepts_center_without_whole_box();}
TEST_F(FetchBoundaryTest, CorrectionsExecuteBeyondDeadBandWithoutArtificialCountGate) {executable_step_and_no_count_gate();}
TEST_F(FetchBoundaryTest, ReplacementWaitsForFeasibleDepthInsideRemainingBounds) {replacement_must_fit_remaining_corridor();}

TEST_F(FetchBoundaryTest, NoQrUsesCameraMetadataAndMapDirectionWithoutConfirmingAnyQr)
{
  no_qr_preparation();
}

TEST_F(FetchBoundaryTest, AutomaticLiftWaitsForFinishedXYAlignment)
{
  distance_staged_motion(false,false,false,true);
}

TEST_F(FetchBoundaryTest, DefaultModeStillRequiresLeftQrBeforeYolo)
{
  qr_still_required();
}

TEST_F(FetchBoundaryTest, StoppingNoQrPreparationReleasesTemporarySubscriptions)
{
  cleanup_camera_preparation();
}

TEST_F(FetchBoundaryTest, NoQrSearchStillStopsOnStaleYoloAndConfiguredDistance)
{
  no_qr_motion_limits();
}

TEST_F(FetchBoundaryTest, FramingStopsOnStaleOrMissingFramesWithinTotalBudget)
{
  no_qr_motion_limits(true);
}

TEST_F(FetchBoundaryTest, LocksFirstEligibleTrackInSearchOrder) {first_target_lock();}
TEST_F(FetchBoundaryTest, MirroredCameraUsesPhysicalSearchOrder) {first_target_lock(true);}
TEST_F(FetchBoundaryTest, FramingRecoversSameIdOrSwitchesAfterTwoSeconds) {target_recovery(false);}
TEST_F(FetchBoundaryTest, WaitingForDepthUsesSameTargetRecoveryRule) {target_recovery(true);}
TEST_F(FetchBoundaryTest, PostStopEmptyFrameResumesSearchBeforeFirstDepthPair) {initial_target_loss_resumes_search();}
TEST_F(FetchBoundaryTest, MeasuredApproachDefersSwitchUntilPostStopFrame) {defer_target_switch_during_approach();}
TEST_F(FetchBoundaryTest, OldIdDepthCannotDriveReplacementGrasp) {locked_depth_pair();}
TEST_F(FetchBoundaryTest, CandidateReasonsAndArrivalAgeDoNotChangeSelection) {candidate_diagnostics();}
TEST_F(FetchBoundaryTest, FirstFailureKeepsEvidenceAcrossActualYoloClose) {failure_diagnostics_survive_close();}

TEST_F(FetchBoundaryTest, OpticalDepthWithinRangeUsesUnchangedGraspWorkspace) {distance_in_range();}
TEST_F(FetchBoundaryTest, DepthApproachUsesMeasuredLegThenBoundedCorrectionAndKeepsCloserLine) {distance_staged_motion();}
TEST_F(FetchBoundaryTest, DepthBandStillCorrectsTargetBeyondArmXLimit) {distance_staged_motion(true);}
TEST_F(FetchBoundaryTest, DepthAlignmentCentersLaterallyBeforeApproachAndRestoresOrigin) {distance_staged_motion(false,true);}
TEST_F(FetchBoundaryTest, DepthAlignmentCanCorrectLeftOfArrivalAndReobserve) {distance_staged_motion(false,true,true);}
TEST_F(FetchBoundaryTest, DepthApproachRetreatsBehindArrivalAndRetainsTotalBound) {retreat_from_initial_observation();}
TEST_F(FetchBoundaryTest, FailedFetchDoesNotLeaveDeliveryPending) {delivery_failure_is_terminal_before_unload();}
TEST_F(FetchBoundaryTest, DepthApproachTravelLimitDoesNotIssueFurtherMotion) {distance_reject(false);}
TEST_F(FetchBoundaryTest, DepthApproachCachesRigidTransformAndShelfTravelLimit) {distance_cache();}
TEST_F(FetchBoundaryTest, DepthApproachStopsAtShelfClearanceLimit) {distance_reject(true);}
TEST_F(FetchBoundaryTest, DepthApproachDoesNotMoveForOutOfHeightTarget) {distance_wrong_height();}

TEST_F(FetchBoundaryTest, MissingBusinessStartDoesNotInventRemoteOwnership)
{
  missing_service("set_business", {{"state", "starting"}}, false, false);
}

TEST_F(FetchBoundaryTest, MissingLocalStopServiceBlocksAndRetainsOwners)
{
  missing_service("set_motion", {{"state", "succeeded"}}, true, true);
}

TEST_F(FetchBoundaryTest, MissingStoppedAcknowledgementRetainsBusiness)
{
  missing_service("wait_stopped", Json::object(), true, false);
}

TEST_F(FetchBoundaryTest, MissingBusinessFinishServiceRetainsBusiness)
{
  missing_service("set_business", {{"state", "finished"}}, true, false);
}

TEST_F(FetchBoundaryTest, ExactEmptyGripTerminalConfirmsEmptyWithoutRetryWhenCanceled)
{
  grip_failure(5, 9, 0, true, true);
}

TEST_F(FetchBoundaryTest, EmptyReasonWithWrongResultKeepsHoldingUnknown)
{
  grip_failure(2, 9, 0, true, false);
}

TEST_F(FetchBoundaryTest, EmptyReasonWithFaultKeepsHoldingUnknown)
{
  grip_failure(5, 9, 1, true, false);
}

TEST_F(FetchBoundaryTest, EmptyPayloadWithWrongActionTerminalKeepsHoldingUnknown)
{
  grip_failure(5, 9, 0, false, false);
}
TEST_F(FetchBoundaryTest, DepthPairAcceptsOffCenterDetectionOnlyAfterStopBarrier) {depth_pair_without_pixel_alignment();}
TEST_F(FetchBoundaryTest, DepthAcceptanceIncludesTwentyCmAndLeftFourCm) {depth_acceptance_band(.20,-.04);}
TEST_F(FetchBoundaryTest, DepthAcceptanceIncludesTwentyEightCmAndRightFourCm) {depth_acceptance_band(.28,.04);}
}  // namespace k1muse_manager

TEST_F(FetchBoundaryTest, McuSuccessUsesFreshIdleWithoutDuplicateArrivalPrecision)
{mcu_success_needs_fresh_idle_not_second_precision_gate();}

TEST_F(FetchBoundaryTest, LeftQrMovesLeftOnceAndRequiresPostStopDepth) {qr_measured_lateral_move(.08);}
TEST_F(FetchBoundaryTest, LeftQrMovesRightUsingSameController) {qr_measured_lateral_move(-.08);}

TEST_F(FetchBoundaryTest, TopOneBoxSettlesOnlyAfterRealResultAndFreshIdle) {top_cycle(1,false);}
TEST_F(FetchBoundaryTest, TopTwoBoxesUseLeftThenHandAndDebitPerBox) {top_cycle(2,false);}
TEST_F(FetchBoundaryTest, TopThreeBoxesUseLeftRightHandAndSettleBeforeCancel) {top_cycle(3,false);}
TEST_F(FetchBoundaryTest, TopUnknownInventoryRemainsUnknown) {top_cycle(3,true);}
TEST_F(FetchBoundaryTest, RestockFrontGraspTransfersToLeftTray) {restock_front_cycle(2);}
TEST_F(FetchBoundaryTest, RestockFrontGraspTransfersToRightTray) {restock_front_cycle(1);}
TEST_F(FetchBoundaryTest, RestockFrontGraspRetainsThirdBoxAfterCarry) {restock_front_cycle(0);}
TEST_F(FetchBoundaryTest, RestockFrontGraspSendsMeasuredLift) {restock_front_cycle(0,true);}
TEST_F(FetchBoundaryTest, RestockExplicitOverrideAcceptsOldRedBox) {restock_front_cycle(1,false,true);}
TEST_F(FetchBoundaryTest, RestockOcrFailureAndTextDoNotChangePickup) {restock_front_cycle(1,false,false,true);}
TEST_F(FetchBoundaryTest, RestockOneBoxReturnsHomeAfterLastPlacement) {restock_finish_batch(1,true,true);}
TEST_F(FetchBoundaryTest, RestockFullFirstBatchReturnsHomeAfterEmptyRevisit) {restock_finish_batch(3,false,true);}
TEST_F(FetchBoundaryTest, RestockFourthBoxReturnsHomeAfterLastPlacement) {restock_finish_batch(4,true,true);}
TEST_F(FetchBoundaryTest, RestockMissingVisionDoesNotEndAsEmpty) {restock_finish_batch(3,false,false);}
TEST_F(FetchBoundaryTest, RestockPlacementStopsAfterBothBoxes) {restock_placement_end(false);}
TEST_F(FetchBoundaryTest, RestockPlacementStopsAtSelectedLayerWhenFull) {restock_placement_end(true);}
TEST_F(FetchBoundaryTest, RestockTriesAllLayersThenShelvesOtherDrugsAndReturnsRemaining) {restock_return_boxes(false,false);}
TEST_F(FetchBoundaryTest, RestockReturnsUnconfirmedHandCargoBeforeAccessingTrays) {restock_return_boxes(true,true);}

TEST_F(FetchBoundaryTest, TopPartialReturnsLeftTrayWithoutRearrangingIntoHand) {top_cycle(3,true,1);}

TEST_F(FetchBoundaryTest, SeeingRightMarkerStartsDepthPositioningThenRequiresPostStopRecheck) {qr_measured_lateral_move(-.08,true);}

TEST_F(FetchStartupTest, VoicePauseAcknowledgementResumesPendingFetchNavigation)
{inference_ready_resumes_business_navigation();}

TEST_F(FetchBoundaryTest, TopCorrectsHighTargetBeforeMovingCloser)
{top_height_before_closing_distance();}

TEST_F(FetchBoundaryTest, FrontOneBoxReturnsInHand) {front_transport_settlement(1);}
TEST_F(FetchBoundaryTest, FrontTwoBoxesSettleLeftThenHand) {front_transport_settlement(2);}
TEST_F(FetchBoundaryTest, FrontThreeBoxesSettleLeftRightThenHand) {front_transport_settlement(3);}
TEST_F(FetchBoundaryTest, FrontCanceledAfterComboCountsActualTray) {front_transport_settlement(3,true);}

TEST_F(FetchBoundaryTest, FrontFinalCarrySettlesBeforePause) {front_transport_settlement(1,false,true);}

TEST_F(FetchStartupTest, DeliveryInvalidConfigDoesNotInvalidateSharedGeometry)
{
  delivery_config();cfg["delivery"]["release_offsets_m"]["hand"]=YAML::Node();save_config();
  std::string error;const auto config=load_fetch_config(dir+"/fetch.yaml",&error);
  EXPECT_TRUE(error.empty());EXPECT_TRUE(config.geometry.camera_rotation);
  EXPECT_FALSE(config.delivery.error.empty());
  EXPECT_THROW(load_fetch_config(dir+"/fetch.yaml"),std::exception);
}
TEST_F(FetchStartupTest, DeliveryMarkerConflictIsLocalToDelivery)
{
  delivery_config(0);start();const auto state=inspect();
  EXPECT_EQ(state["delivery"]["configuration_error"],"delivery_marker_id_conflict");
  EXPECT_TRUE(state["warehouse"]["load_error"].get<std::string>().empty());
  EXPECT_FALSE(state["warehouse"]["loaded_map_id"].is_null());
}
TEST_F(FetchStartupTest, RestockMarkerAcceptsAfterMoreThanEightMoves) {restock_alignment_until_in_band();}
TEST_F(FetchStartupTest, ShelfAndFullShelfReturnSelectDifferentMarkers) {check_shelf_and_return_markers();}
TEST_F(FetchStartupTest, ShelfPlaceHand) {check_placement_command(true,0,19);}
TEST_F(FetchStartupTest, ShelfPlaceRight) {check_placement_command(true,1,21);}
TEST_F(FetchStartupTest, ShelfPlaceLeft) {check_placement_command(true,2,20);}
TEST_F(FetchStartupTest, PlatformPlaceHand) {check_placement_command(false,0,16);}
TEST_F(FetchStartupTest, PlatformPlaceRight) {check_placement_command(false,1,18);}
TEST_F(FetchStartupTest, PlatformPlaceLeft) {check_placement_command(false,2,17);}
TEST_F(FetchStartupTest, PlatformForwardWithClearance) {platform_forward_adjustment();}
TEST_F(FetchStartupTest, DeliveryRestoresAfterCorrection) {delivery_restores_after_correction();}
TEST_F(FetchStartupTest, RejectedDeliveryMovesOnlyRemainingCoordinates)
{delivery_coordinate_rejection(false);}
TEST_F(FetchStartupTest, SecondDeliveryRejectionStopsWithoutSettlement)
{delivery_coordinate_rejection(true);}
TEST_F(FetchStartupTest, DeliveryTargetsAndSuccessfulFactsSurviveLaterFailure)
{delivery_targets_and_settlement();}
TEST_F(FetchStartupTest, DeliveryCorrectsYawEvenWhenMarkerXYZIsAlreadyAligned)
{delivery_targets_and_settlement(true);}
TEST_F(FetchStartupTest, DeliverySearchHeightUsesFloorHeightAndExistingLiftRange)
{
  delivery_config();cfg["geometry"]["lift_zero_height_m"]=.222;
  cfg["delivery"]["marker_search_height_m"]=.60;save_config();
  auto config=load_fetch_config(dir+"/fetch.yaml");
  EXPECT_NEAR(config.delivery.search_height-*config.geometry.lift_zero_height_m,.378,1e-9);
  cfg["delivery"]["marker_search_height_m"]=.65;save_config();
  config=load_fetch_config(dir+"/fetch.yaml");EXPECT_DOUBLE_EQ(config.delivery.search_height,.65);
}
TEST_F(FetchStartupTest, DeliveryReusesTheLocalStopAcknowledgement)
{delivery_waits_for_one_local_stop();}
TEST_F(FetchStartupTest, DeliveryBudgetSurvivesPhaseChangesAndPauses)
{delivery_budget_is_not_a_fetch_budget();}
TEST_F(FetchStartupTest, DeliveryDefaultsToFifteenCentimetresBackwardAfterReady)
{delivery_retreat_target(false);}
TEST_F(FetchStartupTest, DeliveryConfiguredRetreatIsFrozenAcrossPause)
{delivery_retreat_target(true);}

TEST_F(FetchStartupTest, ReadyAndNavigationResumeOverlapWithNavigationFirst) {parallel_ready(true);}
TEST_F(FetchStartupTest, ReadyAndNavigationResumeOverlapWithArmFirst) {parallel_ready(false);}
TEST_F(FetchStartupTest, ResumeFailureRetainsTheInflightReadyArmOwner) {parallel_ready(true,true);}
TEST_F(FetchStartupTest, TransportPoseAndResumeOverlapWithNavigationFirst) {parallel_transport(true);}
TEST_F(FetchStartupTest, TransportPoseAndResumeOverlapWithArmFirst) {parallel_transport(false);}
TEST_F(FetchStartupTest, OperatorUpperRecoveryWaitsForStopAndClearsTransportWithoutMovingArm) {operator_recovery(false);}
TEST_F(FetchStartupTest, OperatorLowerRecoveryOpensAndHomesButKeepsTrayRecords) {operator_recovery(true);}
TEST_F(FetchStartupTest, OperatorFaultRecoveryHomesBeforeOpeningAndDoesNotHomeTwice) {operator_recovery(true,true);}
TEST_F(FetchStartupTest, OperatorRecoveryRetiresLateMotionReplyWithoutContinuingTheOldTask) {operator_recovery(false,false,true);}
TEST_F(FetchStartupTest, EmptySuccessfulStandbyHomesWhileNavigationParks) {standby_parallel();}
