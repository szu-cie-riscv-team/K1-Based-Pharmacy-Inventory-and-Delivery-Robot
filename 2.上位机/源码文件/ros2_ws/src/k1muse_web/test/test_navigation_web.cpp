#include <gtest/gtest.h>
#define K1MUSE_WEB_NO_MAIN
#include "../src/web_operator.cpp"
#include <thread>

class NavigationWebTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    web = std::make_shared<WebOperator>();
    // Exercise the actual gate service/velocity callback without launching hardware.
    web->health_->cancel(); web->mode_ = "NAVIGATION"; web->map_id_ = "map-a";
    web->manager_instance_ = "manager"; web->navigation_context_ = "ctx";
    web->navigation_prepared_ = web->navigation_ready_ = true;
    web->navigation_compute_ = "active";
    web->ensure_task_subscriptions();
    peer = std::make_shared<rclcpp::Node>("navigation_web_peer");
    initial_service = peer->create_service<SetInitialPose>("/set_initial_pose",
      [this](std::shared_ptr<rmw_request_id_t> header, SetInitialPose::Request::SharedPtr request) {
        ++initial_requests;
        if (on_initial_pose) on_initial_pose(*request);
        if (hold_initial) {initial_header = header; return;}
        SetInitialPose::Response response; initial_service->send_response(*header, response);
      });
    nomotion_service = peer->create_service<Empty>("/request_nomotion_update",
      [this](std::shared_ptr<rmw_request_id_t> header, Empty::Request::SharedPtr) {
        ++nomotion_requests;
        if (on_nomotion) on_nomotion();
        if (hold_nomotion) {nomotion_header = header; return;}
        Empty::Response response; nomotion_service->send_response(*header, response);
      });
    control = peer->create_client<Request>("/k1muse/web/navigation/control");
    source = peer->create_publisher<Twist>("/cmd_vel_nav_smoothed", rclcpp::QoS(1).reliable());
    output = peer->create_subscription<Twist>("/cmd_vel", rclcpp::QoS(1).reliable(),
      [this](Twist::ConstSharedPtr value) { last = value->linear.x; ++received; });
    executor.add_node(web); executor.add_node(peer);
    ASSERT_TRUE(until([this] { return control->service_is_ready() && source->get_subscription_count() > 0; }));
  }
  void TearDown() override {
    executor.remove_node(web); executor.remove_node(peer);
    control.reset(); source.reset(); output.reset(); web.reset(); peer.reset();
  }
  bool until(const std::function<bool()> &condition) {
    const auto end = steady() + 2;
    while (steady() < end) {
      executor.spin_some(); if (condition()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return condition();
  }
  void drain() {
    const auto end = steady() + .06;
    while (steady() < end) { executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
  }
  Request::Response set(const std::string &state, uint64_t sequence,
      const std::string &goal = "goal", const std::string &context = "ctx") {
    auto req = std::make_shared<Request::Request>(); req->operation = "set_navigation";
    req->arguments = Json{{"manager_instance", "manager"}, {"context_id", context},
      {"goal_id", goal}, {"sequence", sequence}, {"state", state}}.dump();
    auto future = control->async_send_request(req);
    EXPECT_EQ(executor.spin_until_future_complete(future, std::chrono::seconds(2)), rclcpp::FutureReturnCode::SUCCESS);
    return *future.get();
  }
  void velocity(double x) { Twist v; v.linear.x = x; source->publish(v); }
  void release_browser() { web->expire_session(); }
  void latch_cancel() { web->cancel_latched_ = true; web->gated_ = true; web->zero(); }
  void new_context() { web->navigation_context_ = "new-ctx"; }
  bool occupied() const { return web->motion_busy(); }
  Request::Response business_request(const std::string &op, Json a) {
    a["manager_instance"]="manager"; a["context_id"]="ctx"; a["business_id"]="fetch";
    auto req=std::make_shared<Request::Request>(); req->operation=op; req->arguments=a.dump();
    auto f=control->async_send_request(req);
    EXPECT_EQ(executor.spin_until_future_complete(f,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
    return *f.get();
  }
  void wait_stopped_uses_post_close_odom() {
    stopped_feedback();
    ASSERT_TRUE(business_request("set_business",{{"state","starting"}}).accepted);
    ASSERT_TRUE(business_request("set_motion",{{"state","starting"},{"source","local"},{"goal_id","leg"},{"sequence",1}}).accepted);
    ASSERT_TRUE(business_request("set_motion",{{"state","running"},{"source","local"},{"goal_id","leg"},{"sequence",2}}).accepted);
    ASSERT_TRUE(business_request("set_motion",{{"state","succeeded"},{"source","local"},{"goal_id","leg"},{"sequence",3}}).accepted);
    const auto closed=web->local_gate_closed_ns_;
    ASSERT_GT(closed,0);
    EXPECT_FALSE(web->stopped());

    auto req=std::make_shared<Request::Request>();
    req->operation="wait_stopped";
    req->arguments=Json{{"manager_instance","manager"},{"context_id","ctx"},{"business_id","fetch"}}.dump();
    auto reply=control->async_send_request(req);
    ASSERT_TRUE(until([&]{return web->stop_wait_.has_value();}));
    Odom odom;
    odom.header.stamp=rclcpp::Time(closed);
    web->receive_odom(odom);
    EXPECT_EQ(web->stopped_since_,0.);
    odom.header.stamp=rclcpp::Time(closed+1);
    web->receive_odom(odom);
    EXPECT_GT(web->stopped_since_,0.);
    EXPECT_FALSE(web->stopped());

    web->stopped_since_=steady()-.31;
    const auto stamp=web->now();
    odom.header.stamp=stamp;
    web->receive_odom(odom);
    ASSERT_EQ(executor.spin_until_future_complete(reply,std::chrono::seconds(1)),rclcpp::FutureReturnCode::SUCCESS);
    const auto result=reply.get();
    ASSERT_TRUE(result->accepted);
    EXPECT_EQ(Json::parse(result->result).at("odom_stamp_ns"),stamp.nanoseconds());
  }
  bool manager_ready() const {return web->navigation_client_->service_is_ready();}
  bool operation_running() const {return web->busy();}
  std::string manager_instance() const {return web->manager_instance_;}
  Json operation_error() const {return web->result_["error"];}
  void start_suspend(std::function<void()> next) {
    Request::Request request; request.operation="unit_prepare";
    web->begin(request,"unit_prepare",5); web->suspend_navigation(false,std::move(next));
  }
  void stopped_feedback() {web->odom_at_=steady();web->stopped_since_=steady()-.4;}
  void moving_feedback() {web->odom_at_=steady();web->stopped_since_=0;}
  void start_navigation_preparation() {
    web->target_mode_="NAVIGATION";
    web->initial_available_=false;
    web->map_seen_=true;
    for(const auto * name:{"map_server","amcl"}) {
      web->active_[name]=true;
      web->active_at_[name]=steady();
    }
    Request::Request request;
    request.operation="set_mode";
    web->begin(request,"prepare",5);
  }
  bool initial_pose_available() const {return web->initial_available_;}
  void saved_origin() {web->points_["建图起点"] = {{"x", 1.2}, {"y", -.4}, {"yaw", .6}};}
  bool origin_services_ready() const {
    return web->warehouse_client_->service_is_ready() && web->reset_odometry_client_->service_is_ready();
  }
  void origin_odom(double x, double age) {
    stopped_feedback();
    Odom odom;
    odom.header.stamp = web->now() - rclcpp::Duration::from_seconds(age);
    odom.pose.pose.position.x = x; odom.pose.pose.orientation.w = -1;
    web->receive_odom(odom);
  }
  void pending_goal(bool value) {web->goal_pending_=value;}
  Request::Response browser(const std::string &operation, Json arguments=Json::object()) {
    if (!browser_client) browser_client=peer->create_client<Request>("/k1muse/web/request");
    EXPECT_TRUE(until([this]{return browser_client->service_is_ready();}));
    auto request=std::make_shared<Request::Request>(); request->client_id="browser";
    request->request_id=std::to_string(++browser_sequence); request->operation=operation;
    request->arguments=arguments.dump(); request->token=browser_token;
    auto future=browser_client->async_send_request(request);
    EXPECT_EQ(executor.spin_until_future_complete(future,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
    auto reply=*future.get();
    if(operation=="claim_control") browser_token=Json::parse(reply.result).at("token");
    return reply;
  }
  void localization_entry(bool ready=true) {
    web->navigation_ready_=ready;web->initial_available_=true;
    for(const auto &name:{"controller_server","planner_server","behavior_server","bt_navigator","velocity_smoother"}) {
      web->active_[name]=ready;web->active_at_[name]=steady();
    }
    stopped_feedback();ASSERT_TRUE(browser("claim_control").accepted);
  }
  void navigation_active() {
    for(auto & [name,active]:web->active_) {active=true;web->active_at_[name]=steady();}
  }
  bool localizing() const {return web->stage_=="localize";}
  bool ready_navigation() const {return web->navigation_ready_;}
  bool startup_pending() const {return bool(web->startup_request_);}
  void map_transform() {
    geometry_msgs::msg::TransformStamped t; t.header.frame_id="map";t.child_frame_id="base_link";
    t.header.stamp=web->now()+rclcpp::Duration::from_seconds(.1);t.transform.rotation.w=1;
    ASSERT_TRUE(web->tf_->setTransform(t,"test"));
  }
  void lifecycle_tick() {web->tick();}
  bool localization_subscription() const {return bool(web->localization_pose_sub_);}
  Json global_state() const {return web->operation_state();}
  void reading_status() {
    web->op_name_="warehouse_status";web->stage_="warehouse_inspect";
    web->result_={{"status","running"}};web->warehouse_deadline_=web->deadline_=steady()+10;
  }
  void catalog_io(const std::string & operation) {
    web->op_name_=operation;web->stage_="file";web->result_={{"status","running"}};
    web->deadline_=steady()+10;
  }
  void late_admission() {
    web->navigation_ready_=false;web->stage_="navigate";web->op_name_="navigate";
    web->result_={{"status","running"},{"phase","pending"}};
    web->goal_pending_=true;web->action_sent_at_=steady()-6;web->health();
  }
  void local_velocity(double x) {
    if(!local_source) {local_source=peer->create_publisher<geometry_msgs::msg::TwistStamped>("/k1muse/task/cmd_vel",1);
      EXPECT_TRUE(until([this]{return local_source->get_subscription_count()>0;}));}
    geometry_msgs::msg::TwistStamped m; m.header.stamp=peer->now();m.header.frame_id="base_link";m.twist.linear.x=x;
    local_source->publish(m);
  }
  void resource_pose() {
    web->ensure_tf();web->initial_at_=steady();web->initial_ros_=web->now()-rclcpp::Duration::from_seconds(1);
    web->localization_pose_received_=true;map_transform();
  }
  bool localization_paused() const {return web->localization_paused_;}
  bool localization_service_ready() const {return web->localization_manage_->service_is_ready();}
  void lifecycle_peer(bool hold=false) {
    hold_compute=hold;
    lifecycle_service=peer->create_service<Manage>("/lifecycle_manager_navigation/manage_nodes",
      [this](std::shared_ptr<rmw_request_id_t> header,Manage::Request::SharedPtr request) {
        lifecycle_commands.push_back(request->command);
        if(hold_compute) {lifecycle_header=header;return;}
        Manage::Response reply;reply.success=lifecycle_success;
        lifecycle_service->send_response(*header,reply);
      });
    ASSERT_TRUE(until([this]{return web->manage_->service_is_ready();}));
  }
  auto compute(const std::string &state) {
    auto request=std::make_shared<Request::Request>();request->operation="set_navigation_compute";
    request->request_id="compute-"+std::to_string(++browser_sequence);
    request->arguments=Json{{"manager_instance","manager"},{"context_id","ctx"},
      {"business_id",""},{"state",state}}.dump();
    return control->async_send_request(request);
  }
  void complete_compute(bool success) {
    Manage::Response reply;reply.success=success;
    lifecycle_service->send_response(*lifecycle_header,reply);lifecycle_header.reset();
  }
  std::string compute_state() const {return web->navigation_compute_;}
  bool compute_pending() const {return bool(web->compute_pending_);}
  bool group_paused() {return web->navigation_group_paused();}
  void expire_compute() {web->compute_pending_->started-=16;web->tick();}
  void held_localization_peer() {
    held_localization_service=peer->create_service<Manage>("/lifecycle_manager_localization/manage_nodes",
      [this](std::shared_ptr<rmw_request_id_t> header,Manage::Request::SharedPtr request) {
        held_localization_commands.push_back(request->command);held_localization_header=header;
      });
    ASSERT_TRUE(until([this]{return localization_service_ready();}));
  }
  void complete_localization_group(bool success) {
    Manage::Response reply;reply.success=success;
    held_localization_service->send_response(*held_localization_header,reply);held_localization_header.reset();
  }
  void parallel_resume(bool navigation_first) {
    lifecycle_peer(true);parked_localization_entry();held_localization_peer();
    auto active=compute("active");
    // Both requests must arrive before either group replies, without fresh TF.
    ASSERT_TRUE(until([this]{return bool(lifecycle_header) && bool(held_localization_header);}));
    EXPECT_EQ(lifecycle_commands,(std::vector<uint8_t>{Manage::Request::RESUME}));
    EXPECT_EQ(held_localization_commands,(std::vector<uint8_t>{Manage::Request::RESUME}));
    if(navigation_first) {
      complete_compute(true);ASSERT_TRUE(until([this]{return compute_state()=="active";}));
      EXPECT_EQ(active.wait_for(std::chrono::seconds(0)),std::future_status::timeout);
      EXPECT_FALSE(set("starting",1).accepted);complete_localization_group(true);
    } else {
      complete_localization_group(true);ASSERT_TRUE(until([this]{return !localization_paused();}));
      EXPECT_EQ(active.wait_for(std::chrono::seconds(0)),std::future_status::timeout);
      EXPECT_FALSE(set("starting",1).accepted);complete_compute(true);
    }
    drain();EXPECT_TRUE(compute_pending());EXPECT_EQ(active.wait_for(std::chrono::seconds(0)),std::future_status::timeout);
    EXPECT_FALSE(set("starting",2).accepted);
    resource_pose();lifecycle_tick();
    ASSERT_EQ(executor.spin_until_future_complete(active,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_TRUE(active.get()->accepted);EXPECT_TRUE(ready_navigation());EXPECT_FALSE(compute_pending());
    EXPECT_EQ(lifecycle_commands.size(),1u);EXPECT_EQ(held_localization_commands.size(),1u);
  }
  void parallel_resume_failure(bool localization_failure,bool timeout=false) {
    lifecycle_peer(true);parked_localization_entry();held_localization_peer();
    auto active=compute("active");
    ASSERT_TRUE(until([this]{return bool(lifecycle_header) && bool(held_localization_header);}));
    if(timeout) {expire_compute();}
    else if(localization_failure) {complete_localization_group(false);}
    else {complete_compute(false);}
    ASSERT_EQ(executor.spin_until_future_complete(active,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_FALSE(active.get()->accepted);EXPECT_TRUE(compute_pending());EXPECT_FALSE(ready_navigation());
    EXPECT_FALSE(set("starting",1).accepted);
    if(timeout) {
      complete_compute(true);drain();EXPECT_TRUE(compute_pending());complete_localization_group(true);
    } else if(localization_failure) {complete_compute(true);}
    else {complete_localization_group(true);}
    ASSERT_TRUE(until([this]{return !compute_pending();}));
    EXPECT_FALSE(ready_navigation());EXPECT_FALSE(set("starting",2).accepted);
    EXPECT_EQ(lifecycle_commands.size(),1u);EXPECT_EQ(held_localization_commands.size(),1u);
  }
  void parking_stays_ordered() {
    lifecycle_peer(true);stopped_feedback();held_localization_peer();
    auto parked=compute("parked");
    ASSERT_TRUE(until([this]{return bool(lifecycle_header);}));EXPECT_TRUE(held_localization_commands.empty());
    complete_compute(true);ASSERT_TRUE(until([this]{return bool(held_localization_header);}));
    EXPECT_EQ(held_localization_commands,(std::vector<uint8_t>{Manage::Request::PAUSE}));
    EXPECT_EQ(parked.wait_for(std::chrono::seconds(0)),std::future_status::timeout);
    complete_localization_group(true);
    ASSERT_EQ(executor.spin_until_future_complete(parked,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_TRUE(parked.get()->accepted);EXPECT_TRUE(localization_paused());
  }
  void paused_localization_entry() {
    localization_entry();web->navigation_compute_="paused";
    for(auto &[name,active]:web->active_) {active=false;web->active_at_[name]=steady();}
  }
  void parked_localization_entry() {paused_localization_entry();web->localization_paused_=true;}
  void first_localization_entry() {localization_entry(false);web->navigation_compute_="unknown";}
  void localization_control_peer() {
    manager_service = peer->create_service<Request>("/k1muse/task/navigation/control",
      [this](Request::Request::SharedPtr request,Request::Response::SharedPtr response) {
        if (request->operation == "configure") ++configure_requests;
        response->accepted = true; response->result = "{\"manager_instance\":\"manager\"}";
      });
    lifecycle_service = peer->create_service<Manage>("/lifecycle_manager_navigation/manage_nodes",
      [this](Manage::Request::SharedPtr request,Manage::Response::SharedPtr response) {
        lifecycle_commands.push_back(request->command); navigation_active(); response->success = true;
      });
    navigate_server = rclcpp_action::create_server<Navigate>(peer,"/k1muse/task/navigate",
      [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
    ASSERT_TRUE(until([this]{return manager_ready() && web->manage_->service_is_ready() &&
      web->nav_client_->action_server_is_ready();}));
  }
  void complete_initial() {
    ASSERT_TRUE(initial_header);
    SetInitialPose::Response response; initial_service->send_response(*initial_header,response); initial_header.reset();
  }
  void complete_nomotion() {
    ASSERT_TRUE(nomotion_header);
    Empty::Response response; nomotion_service->send_response(*nomotion_header,response); nomotion_header.reset();
  }
  void expire_localization() {web->deadline_ = steady()-1; web->tick();}
  bool pose_received() const {return web->localization_pose_received_;}
  bool localization_pending() const {return bool(web->localization_request_);}
  rclcpp::Service<SetInitialPose>::SharedPtr initial_service;
  rclcpp::Service<Empty>::SharedPtr nomotion_service;
  rclcpp::Service<Request>::SharedPtr manager_service;
  rclcpp_action::Server<Navigate>::SharedPtr navigate_server;
  std::shared_ptr<rmw_request_id_t> initial_header, nomotion_header;
  std::function<void(const SetInitialPose::Request &)> on_initial_pose;
  std::function<void()> on_nomotion;
  unsigned initial_requests{0}, nomotion_requests{0}, configure_requests{0};
  bool hold_initial{false}, hold_nomotion{false};
  bool hold_compute{false},lifecycle_success{true};
  std::vector<uint8_t> lifecycle_commands;
  rclcpp::Service<Manage>::SharedPtr lifecycle_service;
  std::shared_ptr<rmw_request_id_t> lifecycle_header;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr local_source;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<WebOperator> web;
  rclcpp::Node::SharedPtr peer;
  rclcpp::Service<Manage>::SharedPtr held_localization_service;
  std::shared_ptr<rmw_request_id_t> held_localization_header;
  std::vector<uint8_t> held_localization_commands;
  rclcpp::Client<Request>::SharedPtr control;
  rclcpp::Publisher<Twist>::SharedPtr source;
  rclcpp::Subscription<Twist>::SharedPtr output;
  double last{-99}; unsigned received{0};
  rclcpp::Client<Request>::SharedPtr browser_client; std::string browser_token;unsigned browser_sequence{0};
};

TEST_F(NavigationWebTest, PauseWaitsStoppedAndRealReplyWithoutDroppingPreparedContext) {
  lifecycle_peer(true);moving_feedback();auto pending=compute("paused");
  ASSERT_TRUE(until([this]{return compute_pending();}));
  EXPECT_TRUE(lifecycle_commands.empty());EXPECT_TRUE(ready_navigation());
  stopped_feedback();lifecycle_tick();
  ASSERT_TRUE(until([this]{return bool(lifecycle_header);}));
  EXPECT_EQ(compute_state(),"pausing");EXPECT_EQ(lifecycle_commands,(std::vector<uint8_t>{Manage::Request::PAUSE}));
  EXPECT_EQ(pending.wait_for(std::chrono::seconds(0)),std::future_status::timeout);
  complete_compute(true);
  ASSERT_EQ(executor.spin_until_future_complete(pending,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(pending.get()->accepted);EXPECT_EQ(compute_state(),"paused");EXPECT_TRUE(ready_navigation());
  EXPECT_TRUE(group_paused()); // Confirmed PAUSE replaces any earlier active-state cache.
  auto duplicate=compute("paused");
  ASSERT_EQ(executor.spin_until_future_complete(duplicate,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(duplicate.get()->accepted);EXPECT_EQ(lifecycle_commands.size(),1u);
  stopped_feedback();ASSERT_TRUE(business_request("set_business",{{"state","starting"}}).accepted);
  EXPECT_TRUE(business_request("set_motion",{{"state","starting"},{"source","local"},{"goal_id","local"},{"sequence",1}}).accepted);
}

TEST_F(NavigationWebTest, ResumeUsesNativeResumeAndPreventsEarlyNavigationSource) {
  lifecycle_peer();stopped_feedback();auto pause=compute("paused");
  ASSERT_EQ(executor.spin_until_future_complete(pause,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(pause.get()->accepted);hold_compute=true;auto resume=compute("active");
  ASSERT_TRUE(until([this]{return bool(lifecycle_header);}));
  EXPECT_FALSE(set("starting",1).accepted);EXPECT_EQ(compute_state(),"resuming");
  complete_compute(true);
  ASSERT_EQ(executor.spin_until_future_complete(resume,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(resume.get()->accepted);EXPECT_TRUE(set("starting",1).accepted);
  EXPECT_EQ(lifecycle_commands,(std::vector<uint8_t>{Manage::Request::PAUSE,Manage::Request::RESUME}));
}

TEST_F(NavigationWebTest, FailedTransitionDoesNotClaimPausedOrRetry) {
  lifecycle_peer();lifecycle_success=false;stopped_feedback();auto pending=compute("paused");
  ASSERT_EQ(executor.spin_until_future_complete(pending,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(pending.get()->accepted);EXPECT_EQ(compute_state(),"unknown");EXPECT_FALSE(ready_navigation());
  auto again=compute("paused");
  ASSERT_EQ(executor.spin_until_future_complete(again,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(again.get()->accepted);EXPECT_EQ(lifecycle_commands.size(),1u);
}

TEST_F(NavigationWebTest, TimeoutRetainsTransitionAndLateReplyDoesNotRestorePrepared) {
  lifecycle_peer(true);stopped_feedback();auto pending=compute("paused");
  ASSERT_TRUE(until([this]{return bool(lifecycle_header);}));expire_compute();
  ASSERT_EQ(executor.spin_until_future_complete(pending,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(pending.get()->accepted);EXPECT_EQ(compute_state(),"unknown");EXPECT_TRUE(compute_pending());
  complete_compute(true);ASSERT_TRUE(until([this]{return !compute_pending();}));
  EXPECT_EQ(compute_state(),"paused");EXPECT_FALSE(ready_navigation());EXPECT_EQ(lifecycle_commands.size(),1u);
}

TEST_F(NavigationWebTest, PausedIdleRelocalizationKeepsComputeStateAndSkipsStartup) {
  paused_localization_entry();unsigned startups=0,configured=0;
  auto manager=peer->create_service<Request>("/k1muse/task/navigation/control",
    [&](Request::Request::SharedPtr request,Request::Response::SharedPtr response) {
      if(request->operation=="configure") ++configured;
      response->accepted=true;response->result="{\"manager_instance\":\"manager\"}";
    });
  auto startup=peer->create_service<Manage>("/lifecycle_manager_navigation/manage_nodes",
    [&](Manage::Request::SharedPtr,Manage::Response::SharedPtr response){++startups;response->success=true;});
  auto navigate=rclcpp_action::create_server<Navigate>(peer,"/k1muse/task/navigate",
    [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
    [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
  auto amcl=peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(until([&]{return manager_ready();}));stopped_feedback();
  ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return localizing();}));map_transform();
  ASSERT_TRUE(until([&]{return amcl->get_subscription_count()>0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose;pose.header.frame_id="map";pose.header.stamp=peer->now();amcl->publish(pose);
  ASSERT_TRUE(until([this]{return ready_navigation();}));
  EXPECT_EQ(startups,0u);EXPECT_EQ(configured,1u);EXPECT_EQ(compute_state(),"paused");
}

TEST_F(NavigationWebTest, NavigationModeWaitsForStoppedOdometryBeforeInitialPose) {
  start_navigation_preparation();
  moving_feedback();
  lifecycle_tick();
  EXPECT_TRUE(operation_running());
  EXPECT_FALSE(initial_pose_available());
  stopped_feedback();
  lifecycle_tick();
  EXPECT_FALSE(operation_running());
  EXPECT_TRUE(initial_pose_available());
}

TEST_F(NavigationWebTest, FirstStartupEstablishesActiveComputeAndContainerDefault) {
  first_localization_entry();unsigned startups=0;
  EXPECT_TRUE(web->get_parameter("navigation_use_composition").as_bool());
  auto manager=peer->create_service<Request>("/k1muse/task/navigation/control",
    [](Request::Request::SharedPtr,Request::Response::SharedPtr response) {
      response->accepted=true;response->result="{\"manager_instance\":\"manager\"}";
    });
  auto startup=peer->create_service<Manage>("/lifecycle_manager_navigation/manage_nodes",
    [&](Manage::Request::SharedPtr request,Manage::Response::SharedPtr response) {
      EXPECT_EQ(request->command,Manage::Request::STARTUP);++startups;
      navigation_active();response->success=true;
    });
  auto navigate=rclcpp_action::create_server<Navigate>(peer,"/k1muse/task/navigate",
    [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
    [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
  auto amcl=peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(until([&]{return manager_ready();}));stopped_feedback();
  ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return localizing();}));map_transform();
  ASSERT_TRUE(until([&]{return amcl->get_subscription_count()>0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose;pose.header.frame_id="map";pose.header.stamp=peer->now();amcl->publish(pose);
  ASSERT_TRUE(until([this]{return ready_navigation();}));
  EXPECT_EQ(startups,1u);EXPECT_EQ(compute_state(),"active");
}

TEST_F(NavigationWebTest, StationaryOldScanGetsOneOrderedRefreshBeforeNavigationStartup) {
  first_localization_entry(); localization_control_peer();
  auto amcl = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  on_initial_pose = [&](const SetInitialPose::Request &request) {
    EXPECT_EQ(nomotion_requests,0u); EXPECT_EQ(request.pose.pose.pose.position.x,0.0);
    EXPECT_FALSE(localization_subscription());
    geometry_msgs::msg::PoseWithCovarianceStamped pose; pose.header.frame_id = "map";
    pose.header.stamp = peer->now()-rclcpp::Duration::from_seconds(.034);
    amcl->publish(pose); map_transform();
  };
  on_nomotion = [&] {
    EXPECT_EQ(initial_requests,1u); EXPECT_FALSE(pose_received());
    geometry_msgs::msg::PoseWithCovarianceStamped pose; pose.header.frame_id = "map";
    pose.header.stamp = peer->now()-rclcpp::Duration::from_seconds(.050); amcl->publish(pose);
  };
  stopped_feedback(); ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return ready_navigation();})); drain();
  EXPECT_EQ(initial_requests,1u); EXPECT_EQ(nomotion_requests,1u); EXPECT_EQ(configure_requests,1u);
  EXPECT_EQ(lifecycle_commands,(std::vector<uint8_t>{Manage::Request::STARTUP}));
  EXPECT_FALSE(localization_subscription()); EXPECT_FALSE(localization_pending());
}

TEST_F(NavigationWebTest, InitialPoseAndRefreshRepliesBothPrecedeNavigationReadiness) {
  first_localization_entry(); localization_control_peer(); hold_initial = hold_nomotion = true;
  auto amcl = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  geometry_msgs::msg::PoseWithCovarianceStamped cached; cached.header.frame_id="map";
  cached.header.stamp=peer->now()-rclcpp::Duration::from_seconds(.034); amcl->publish(cached); drain();
  stopped_feedback(); ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return bool(initial_header);})); drain();
  EXPECT_EQ(initial_requests,1u); EXPECT_EQ(nomotion_requests,0u); EXPECT_TRUE(lifecycle_commands.empty());
  complete_initial(); ASSERT_TRUE(until([this]{return bool(nomotion_header);}));
  drain(); EXPECT_FALSE(pose_received());  // The old latched pose must not confirm this operation.
  ASSERT_TRUE(until([&]{return amcl->get_subscription_count()>0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose; pose.header.frame_id="map"; pose.header.stamp=peer->now();
  amcl->publish(pose); map_transform();
  ASSERT_TRUE(until([this]{return pose_received();})); drain();
  EXPECT_FALSE(ready_navigation()); EXPECT_TRUE(lifecycle_commands.empty()); EXPECT_EQ(configure_requests,0u);
  complete_nomotion(); ASSERT_TRUE(until([this]{return ready_navigation();})); drain();
  EXPECT_EQ(initial_requests,1u); EXPECT_EQ(nomotion_requests,1u); EXPECT_EQ(configure_requests,1u);
}

TEST_F(NavigationWebTest, LateInitialPoseReplyAfterTimeoutDoesNotRequestRefresh) {
  localization_entry(); localization_control_peer(); hold_initial = true;
  stopped_feedback(); ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return bool(initial_header);})); expire_localization();
  EXPECT_FALSE(operation_running()); EXPECT_FALSE(ready_navigation()); EXPECT_FALSE(localization_pending());
  EXPECT_FALSE(localization_subscription()); complete_initial(); drain();
  EXPECT_EQ(initial_requests,1u); EXPECT_EQ(nomotion_requests,0u);
}

TEST_F(NavigationWebTest, LateRefreshReplyAfterTimeoutDoesNotRestoreReadiness) {
  first_localization_entry(); localization_control_peer(); hold_nomotion = true;
  auto amcl = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  stopped_feedback(); ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return bool(nomotion_header);})); expire_localization(); complete_nomotion(); drain();
  EXPECT_FALSE(operation_running()); EXPECT_FALSE(ready_navigation()); EXPECT_FALSE(localization_pending());
  EXPECT_FALSE(localization_subscription()); EXPECT_EQ(nomotion_requests,1u);
  EXPECT_TRUE(lifecycle_commands.empty()); EXPECT_EQ(configure_requests,0u);
}

TEST_F(NavigationWebTest, IdleReadyRelocalizationWaitsNewAmclAndSkipsStartup) {
  localization_entry();unsigned startups=0,configured=0;
  auto manager=peer->create_service<Request>("/k1muse/task/navigation/control",
    [&](Request::Request::SharedPtr request,Request::Response::SharedPtr response) {
      if(request->operation=="configure") ++configured;
      response->accepted=true;response->result=Json{{"manager_instance","manager"}}.dump();
    });
  auto startup=peer->create_service<Manage>("/lifecycle_manager_navigation/manage_nodes",
    [&](Manage::Request::SharedPtr,Manage::Response::SharedPtr response){++startups;response->success=true;});
  auto navigate=rclcpp_action::create_server<Navigate>(peer,"/k1muse/task/navigate",
    [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
    [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
  auto amcl=peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(until([&]{return manager_ready();}));stopped_feedback();
  ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return localizing();}));map_transform();lifecycle_tick();
  EXPECT_FALSE(ready_navigation());EXPECT_EQ(configured,0u);EXPECT_TRUE(localization_subscription());
  ASSERT_TRUE(until([&]{return amcl->get_subscription_count()>0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose;pose.header.frame_id="map";
  pose.header.stamp=peer->now();amcl->publish(pose);
  ASSERT_TRUE(until([this]{return ready_navigation();}));
  EXPECT_EQ(startups,0u);EXPECT_EQ(configured,1u);EXPECT_FALSE(localization_subscription());
}

TEST_F(NavigationWebTest, OriginResetWaitsForArmRecoveryAndFreshZeroOdomBeforeSavedPose) {
  localization_entry(); localization_control_peer(); saved_origin();
  std::string recovery_status = "failed";
  unsigned recovery_requests = 0, odom_resets = 0;
  auto task = peer->create_service<Request>("/k1muse/task/control",
    [&](Request::Request::SharedPtr req, Request::Response::SharedPtr reply) {
      if (req->operation == "recover_lower") ++recovery_requests;
      else EXPECT_EQ(req->operation, "inspect");
      reply->accepted = true;
      reply->result = Json{{"operator_recovery", {{"status", recovery_status},
        {"error", recovery_status == "failed" ? "ARM recovery failed" : ""}}}}.dump();
    });
  auto reset = peer->create_service<Trigger>("/k1muse/chassis/reset_odometry",
    [&](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
      ++odom_resets; reply->success = true;
    });
  ASSERT_TRUE(until([&] {return origin_services_ready();}));
  stopped_feedback(); ASSERT_TRUE(browser("recover_origin").accepted);
  ASSERT_TRUE(until([&] {return !operation_running();}));
  EXPECT_EQ(operation_error(), "ARM recovery failed");
  EXPECT_EQ(odom_resets, 0u);

  recovery_status = "running";
  stopped_feedback(); ASSERT_TRUE(browser("recover_origin").accepted);
  ASSERT_TRUE(until([&] {return recovery_requests == 2;}));
  EXPECT_EQ(odom_resets, 0u);
  recovery_status = "succeeded";
  ASSERT_TRUE(until([&] {return global_state().value("stage", "") == "wait_origin_odom";}));
  EXPECT_EQ(odom_resets, 1u);
  EXPECT_FALSE(ready_navigation());
  origin_odom(0, 2);  // Predates the reset request.
  origin_odom(.2, 0);
  EXPECT_EQ(initial_requests, 0u);
  hold_initial = true;
  on_initial_pose = [](const SetInitialPose::Request &request) {
    EXPECT_DOUBLE_EQ(request.pose.pose.pose.position.x, 1.2);
    EXPECT_DOUBLE_EQ(request.pose.pose.pose.position.y, -.4);
    EXPECT_NEAR(request.pose.pose.pose.orientation.z, std::sin(.3), 1e-9);
  };
  origin_odom(0, 0);
  ASSERT_TRUE(until([&] {return bool(initial_header);}));
  EXPECT_EQ(initial_requests, 1u);
  EXPECT_FALSE(ready_navigation());
  auto amcl = peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/amcl_pose", rclcpp::QoS(1).reliable().transient_local());
  complete_initial();
  ASSERT_TRUE(until([&] {return localizing() && amcl->get_subscription_count() > 0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id = "map"; pose.header.stamp = peer->now();
  amcl->publish(pose); map_transform();
  ASSERT_TRUE(until([&] {return ready_navigation();}));
  EXPECT_EQ(configure_requests, 1u);
  EXPECT_TRUE(lifecycle_commands.empty());
}

TEST_F(NavigationWebTest, RelocalizationRejectsPendingGoalBusinessAndMovingOdometry) {
  localization_entry();
  const Json pose={{"x",0},{"y",0},{"yaw",0}};
  ASSERT_TRUE(business_request("set_business",{{"state","starting"}}).accepted);
  EXPECT_TRUE(global_state()["motion_busy"].get<bool>());
  EXPECT_EQ(browser("set_initial_pose",pose).error,"relocalization_busy: wait for the real task terminal");
  stopped_feedback();ASSERT_TRUE(business_request("set_business",{{"state","finished"},{"allow_motion",true}}).accepted);
  pending_goal(true);EXPECT_FALSE(browser("set_initial_pose",pose).accepted);pending_goal(false);
  moving_feedback();EXPECT_EQ(browser("set_initial_pose",pose).error,"relocalization_requires_fresh_stopped_odometry");
  EXPECT_FALSE(localization_subscription());
}

TEST_F(NavigationWebTest, StartupRequiresItsReplyEvenIfComponentsAlreadyReportActive) {
  localization_entry(false);
  auto manager=peer->create_service<Request>("/k1muse/task/navigation/control",
    [](Request::Request::SharedPtr,Request::Response::SharedPtr response) {
      response->accepted=true;response->result="{\"manager_instance\":\"manager\"}";
    });
  std::shared_ptr<rmw_request_id_t> held;
  auto startup=peer->create_service<Manage>("/lifecycle_manager_navigation/manage_nodes",
    [&](std::shared_ptr<rmw_request_id_t> header,Manage::Request::SharedPtr){held=header;});
  auto amcl=peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(until([this]{return manager_ready();}));stopped_feedback();
  ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return localizing();}));map_transform();
  ASSERT_TRUE(until([&]{return amcl->get_subscription_count()>0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose;pose.header.frame_id="map";pose.header.stamp=peer->now();amcl->publish(pose);
  ASSERT_TRUE(until([&]{return bool(held);}));EXPECT_TRUE(startup_pending());
  navigation_active();lifecycle_tick();EXPECT_FALSE(ready_navigation());
  Manage::Response rejected;rejected.success=false;startup->send_response(*held,rejected);
  ASSERT_TRUE(until([this]{return !operation_running();}));
  EXPECT_FALSE(ready_navigation());EXPECT_FALSE(startup_pending());EXPECT_FALSE(localization_subscription());
}

TEST_F(NavigationWebTest, MissingActionReplyIsVisibleAndDoesNotReleaseOrReplayTheGoal) {
  late_admission();EXPECT_TRUE(operation_running());
  const auto state=global_state();EXPECT_EQ(state["phase"],"admission_unresolved");
  EXPECT_TRUE(state["web_busy"].get<bool>());EXPECT_FALSE(localization_subscription());
}
TEST_F(NavigationWebTest, ReadOnlyStatusQueryDoesNotInterruptExternalTaskMotionHandoffs) {
  reading_status();stopped_feedback();
  ASSERT_TRUE(business_request("set_business",{{"state","starting"}}).accepted);
  EXPECT_TRUE(global_state()["motion_busy"].get<bool>());
  EXPECT_TRUE(business_request("set_motion",{{"state","starting"},{"source","local"},{"goal_id","leg"},{"sequence",1}}).accepted);
  EXPECT_TRUE(business_request("set_motion",{{"state","succeeded"},{"source","local"},{"goal_id","leg"},{"sequence",2}}).accepted);
}
TEST_F(NavigationWebTest, ConfigFileOperationsDoNotInterruptBusinessMotionHandoffs) {
  uint64_t sequence=0;
  for(const auto operation:{"drug_catalog_get","drug_catalog_save","voice_intent_get","voice_intent_save_cloud","voice_intent_save_prompt","voice_intent_set_mode"}) {
    const auto leg=std::string(operation)+"-leg";
    catalog_io(operation);stopped_feedback();
    ASSERT_TRUE(business_request("set_business",{{"state","starting"}}).accepted)<<operation;
    ASSERT_TRUE(business_request("set_motion",{{"state","starting"},{"source","local"},{"goal_id",leg},{"sequence",++sequence}}).accepted)<<operation;
    ASSERT_TRUE(business_request("set_motion",{{"state","running"},{"source","local"},{"goal_id",leg},{"sequence",++sequence}}).accepted)<<operation;
    local_velocity(.1);ASSERT_TRUE(until([this]{return last==.1;}));
    ASSERT_TRUE(business_request("set_motion",{{"state","succeeded"},{"source","local"},{"goal_id",leg},{"sequence",++sequence}}).accepted);
    stopped_feedback();
    ASSERT_TRUE(business_request("set_business",{{"state","finished"},{"allow_motion",true}}).accepted);
    EXPECT_TRUE(operation_running());EXPECT_FALSE(occupied());
  }
}

TEST_F(NavigationWebTest, ExternalGoalDrivesWithoutBrowserOrWebActionHandle) {
  ASSERT_TRUE(set("starting", 1).accepted);
  velocity(.1); drain(); EXPECT_EQ(received, 0u);
  ASSERT_TRUE(set("running", 2).accepted);
  velocity(.1); ASSERT_TRUE(until([this] { return last == .1; }));
  release_browser(); velocity(.2); ASSERT_TRUE(until([this] { return last == .2; }));
  ASSERT_TRUE(set("succeeded", 3).accepted);
  ASSERT_TRUE(until([this] { return last == 0; }));
  velocity(.3); drain(); EXPECT_EQ(last, 0); EXPECT_FALSE(occupied());
}

TEST_F(NavigationWebTest, CancelLatchAndOldControlsCannotReopenOrReleaseAnotherGoal) {
  ASSERT_TRUE(set("starting", 1).accepted); ASSERT_TRUE(set("running", 2).accepted);
  latch_cancel(); EXPECT_FALSE(set("running", 3).accepted);
  ASSERT_TRUE(set("stopping", 4).accepted); EXPECT_TRUE(occupied());
  new_context();  // Suspend changes the configuration, not the old goal's close identity.
  ASSERT_TRUE(set("canceled", 5).accepted); EXPECT_FALSE(occupied());
  EXPECT_FALSE(set("running", 2).accepted);
  EXPECT_FALSE(set("starting", 6, "other", "ctx").accepted);
}

TEST_F(NavigationWebTest, StoppingBlocksNewSourcesUntilTerminalClose) {
  ASSERT_TRUE(set("starting", 1).accepted); ASSERT_TRUE(set("running", 2).accepted);
  ASSERT_TRUE(set("stopping", 3).accepted);
  EXPECT_FALSE(set("running", 4).accepted);
  EXPECT_FALSE(set("starting", 5, "new-goal").accepted);
  ASSERT_TRUE(set("failed", 6).accepted);
  ASSERT_TRUE(set("starting", 7, "new-goal").accepted);
  EXPECT_FALSE(set("failed", 8, "goal").accepted);
  EXPECT_TRUE(occupied());
  ASSERT_TRUE(set("failed", 9, "new-goal").accepted);
}

TEST_F(NavigationWebTest, IdleManagerRestartRehandshakesOnceAfterExplicitRejection) {
  std::vector<std::string> calls;
  auto manager = peer->create_service<Request>("/k1muse/task/navigation/control",
    [&](Request::Request::SharedPtr request, Request::Response::SharedPtr response) {
      calls.push_back(request->operation);
      response->accepted = calls.size() != 1;
      response->error = response->accepted ? "" : "navigation_context_changed";
      response->result = Json{{"manager_instance","restarted"},{"context_id","fresh"},{"busy",false}}.dump();
    });
  ASSERT_TRUE(until([this] {return manager_ready();}));
  bool continued = false;
  start_suspend([&] {continued = true;});
  ASSERT_TRUE(until([&] {return continued;}));
  EXPECT_EQ(calls,(std::vector<std::string>{"suspend","get_context","suspend"}));
  EXPECT_EQ(manager_instance(),"restarted");
}

TEST_F(NavigationWebTest, RepeatedContextRejectionDoesNotLoopOrReplayGoals) {
  unsigned calls = 0;
  auto manager = peer->create_service<Request>("/k1muse/task/navigation/control",
    [&](Request::Request::SharedPtr request, Request::Response::SharedPtr response) {
      ++calls; response->accepted = request->operation == "get_context";
      response->error = response->accepted ? "" : "navigation_context_changed";
      response->result = Json{{"manager_instance","restarted"},{"context_id","fresh"},{"busy",false}}.dump();
    });
  ASSERT_TRUE(until([this] {return manager_ready();}));
  bool continued = false;
  start_suspend([&] {continued = true;});
  ASSERT_TRUE(until([this] {return !operation_running();}));
  EXPECT_FALSE(continued); EXPECT_EQ(calls,3u);
  EXPECT_EQ(operation_error(),"navigation_context_changed");
}

TEST_F(NavigationWebTest, BusinessReservesGapsAndSelectsOnlyLocalSource) {
  stopped_feedback();
  ASSERT_TRUE(business_request("set_business",{{"state","starting"}}).accepted);
  EXPECT_FALSE(set("starting",1).accepted);
  ASSERT_TRUE(business_request("set_motion",{{"state","starting"},{"source","local"},{"goal_id","leg"},{"sequence",2}}).accepted);
  ASSERT_TRUE(business_request("set_motion",{{"state","running"},{"source","local"},{"goal_id","leg"},{"sequence",3}}).accepted);
  velocity(.2);drain();EXPECT_NE(last,.2);
  local_velocity(.1);ASSERT_TRUE(until([this]{return last==.1;}));
  ASSERT_TRUE(business_request("set_motion",{{"state","succeeded"},{"source","local"},{"goal_id","leg"},{"sequence",4}}).accepted);
  EXPECT_TRUE(occupied());stopped_feedback();
  ASSERT_TRUE(business_request("set_business",{{"state","finished"},{"allow_motion",true}}).accepted);
  EXPECT_FALSE(occupied());
}
TEST_F(NavigationWebTest, LocalStopAcknowledgesOnlyOdometryAfterClosing) {
  wait_stopped_uses_post_close_odom();
}
TEST_F(NavigationWebTest, LocalInputTimeoutClosesGateButRetainsBusiness) {
  stopped_feedback();ASSERT_TRUE(business_request("set_business",{{"state","starting"}}).accepted);
  ASSERT_TRUE(business_request("set_motion",{{"state","starting"},{"source","local"},{"goal_id","leg"},{"sequence",1}}).accepted);
  ASSERT_TRUE(business_request("set_motion",{{"state","running"},{"source","local"},{"goal_id","leg"},{"sequence",2}}).accepted);
  local_velocity(.1);ASSERT_TRUE(until([this]{return last==.1;}));
  ASSERT_TRUE(until([this]{return last==0;}));EXPECT_TRUE(occupied());EXPECT_FALSE(set("starting",3).accepted);
}
TEST_F(NavigationWebTest, CompositionChoiceCannotHotSwitchAnActiveStack) {
  EXPECT_TRUE(web->get_parameter("navigation_use_composition").as_bool());
  EXPECT_FALSE(web->set_parameter(rclcpp::Parameter("navigation_use_composition", false)).successful);
}

TEST_F(NavigationWebTest, ParkedRetainsPreparationAndResumesBothGroups) {
  lifecycle_peer();stopped_feedback();
  std::vector<uint8_t> localization_commands;
  auto localization=peer->create_service<Manage>("/lifecycle_manager_localization/manage_nodes",
    [&](Manage::Request::SharedPtr request,Manage::Response::SharedPtr response) {
      localization_commands.push_back(request->command);response->success=true;
      if(request->command==Manage::Request::RESUME) resource_pose();
    });
  ASSERT_TRUE(until([&]{return localization_service_ready();}));
  auto parked=compute("parked");
  ASSERT_TRUE(until([&]{return parked.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
  ASSERT_TRUE(parked.get()->accepted);EXPECT_TRUE(localization_paused());
  EXPECT_EQ(lifecycle_commands,(std::vector<uint8_t>{Manage::Request::PAUSE}));
  EXPECT_EQ(localization_commands,(std::vector<uint8_t>{Manage::Request::PAUSE}));
  auto active=compute("active");
  ASSERT_TRUE(until([&]{return active.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
  ASSERT_TRUE(active.get()->accepted);EXPECT_FALSE(localization_paused());
  EXPECT_EQ(lifecycle_commands,(std::vector<uint8_t>{Manage::Request::PAUSE,Manage::Request::RESUME}));
  EXPECT_EQ(localization_commands,(std::vector<uint8_t>{Manage::Request::PAUSE,Manage::Request::RESUME}));
  EXPECT_EQ(compute_state(),"active");
}

TEST_F(NavigationWebTest, ParkedIdleRelocalizationResumesLocalizationWithoutStartingNavigation) {
  parked_localization_entry();unsigned startups=0,configured=0,resumes=0;
  auto localization=peer->create_service<Manage>("/lifecycle_manager_localization/manage_nodes",
    [&](Manage::Request::SharedPtr request,Manage::Response::SharedPtr response) {
      EXPECT_EQ(request->command,Manage::Request::RESUME);++resumes;response->success=true;
    });
  auto manager=peer->create_service<Request>("/k1muse/task/navigation/control",
    [&](Request::Request::SharedPtr request,Request::Response::SharedPtr response) {
      if(request->operation=="configure") ++configured;
      response->accepted=true;response->result="{\"manager_instance\":\"manager\"}";
    });
  auto startup=peer->create_service<Manage>("/lifecycle_manager_navigation/manage_nodes",
    [&](Manage::Request::SharedPtr,Manage::Response::SharedPtr response){++startups;response->success=true;});
  auto navigate=rclcpp_action::create_server<Navigate>(peer,"/k1muse/task/navigate",
    [](const auto &,auto){return rclcpp_action::GoalResponse::REJECT;},
    [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto){});
  auto amcl=peer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/amcl_pose",rclcpp::QoS(1).reliable().transient_local());
  ASSERT_TRUE(until([&]{return manager_ready();}));stopped_feedback();
  ASSERT_TRUE(browser("set_initial_pose",{{"x",0},{"y",0},{"yaw",0}}).accepted);
  ASSERT_TRUE(until([this]{return localizing();}));map_transform();
  ASSERT_TRUE(until([&]{return amcl->get_subscription_count()>0;}));
  geometry_msgs::msg::PoseWithCovarianceStamped pose;pose.header.frame_id="map";pose.header.stamp=peer->now();amcl->publish(pose);
  ASSERT_TRUE(until([this]{return ready_navigation();}));
  EXPECT_EQ(resumes,1u);EXPECT_FALSE(localization_paused());
  EXPECT_EQ(startups,0u);EXPECT_EQ(configured,1u);EXPECT_EQ(compute_state(),"paused");
}

TEST_F(NavigationWebTest, ParkedResumeOverlapsGroupsWhenNavigationRepliesFirst) {parallel_resume(true);}
TEST_F(NavigationWebTest, ParkedResumeOverlapsGroupsWhenLocalizationRepliesFirst) {parallel_resume(false);}
TEST_F(NavigationWebTest, LocalizationFailureRetainsTheOtherResumeOwner) {parallel_resume_failure(true);}
TEST_F(NavigationWebTest, NavigationFailureRetainsTheOtherResumeOwner) {parallel_resume_failure(false);}
TEST_F(NavigationWebTest, ParallelResumeTimeoutTracksBothLateRepliesWithoutPreparingAgain) {parallel_resume_failure(false,true);}
TEST_F(NavigationWebTest, ParkingStillPausesNavigationBeforeLocalization) {parking_stays_ordered();}
