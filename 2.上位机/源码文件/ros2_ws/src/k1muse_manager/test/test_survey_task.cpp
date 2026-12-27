#include <gtest/gtest.h>
#include <algorithm>
#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2_ros/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <fstream>
#include <thread>
#include <cstdlib>
#include <unistd.h>
#include <rcl/time.h>

using namespace k1muse_manager;
class SurveyPeerTest:public ::testing::Test
{
protected:
  struct Snapshot {rclcpp::Time stamp;double x,y,z;};
  virtual std::optional<double> sweep_override() const {return std::nullopt;}
  virtual unsigned rescans() const {return 1;}
  virtual void customize_scene(Json &) const {}
  static void SetUpTestSuite() {rclcpp::init(0,nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override {
    const auto base=std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    dir=std::string(base?base:"/tmp")+"/survey-peer-XXXXXX";ASSERT_NE(mkdtemp(dir.data()),nullptr);
    auto cfg=YAML::LoadFile(std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR)+"/fetch.default.yaml");
    cfg["geometry"]["color_optical_origin_xy_in_base_m"]=YAML::Load("[0,0]");
    cfg["geometry"]["color_optical_to_base_quaternion_xyzw"]=YAML::Load("[0.5,-0.5,0.5,-0.5]");
    cfg["search"]["position_tolerance_m"]=.005; // Endpoint assertions use a 6 mm bound.
    cfg["search"]["speed_mps"]=.12;cfg["limits"]["observation_timeout_sec"]=2.;
    cfg["qr"]["alignment_timeout_sec"]=6.;cfg["route"]["return_point"]="origin";
    cfg["grasp"]["front"]["poses"]["ready"]=YAML::Load("[0.1,0,0.1,0,0]");
    {std::ofstream f(dir+"/fetch.yaml");f<<cfg;}
    auto survey=YAML::LoadFile(std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR)+"/survey.yaml");survey["enabled"]=true;
    survey["match_distance_m"]=.02;
    survey["max_rescans"]=rescans();
    if(sweep_override()) {survey["sweep_speed_mps"]=*sweep_override();}
    else {survey["sweep_speed_mps"]=YAML::Node(YAML::NodeType::Null);}
    {std::ofstream f(dir+"/survey.yaml");f<<survey;}
    const auto level=[](int id,double height,const std::string & drug="test") -> Json {
      return {{"layer",id},{"height_m",height},{"drug",drug},{"fetch",nullptr},
        {"qr",{{"left",{{"x_m",0.},{"z_m",height}}},{"right",{{"x_m",.18},{"z_m",height}}}}}};
    };
    Json shelves=Json::array();
    for(const auto name:{"B","A"}) {
      shelves.push_back({{"id",name},{"name",name},{"width_m",.18},{"depth_m",.2},
        {"pose",{{"x_m",0.},{"y_m",std::string(name)=="B"?1.:0.},{"yaw_rad",0.}}},
        {"levels",Json::array({level(3,.6),level(1,.3),level(2,.4,"")})}});
      for (auto & row : shelves.back()["levels"]) {
        const int base = (std::string(name)=="B" ? 6 : 0) + (row["layer"].get<int>()-1)*2;
        row["fetch"]={{"class_id",std::string(name)=="A"?(base==0?"jiujing":"ganmaoling"):(base==6?"amoxilin":"buluofen")},
          {"grasp",nullptr},{"roi",nullptr},{"search_min_m",nullptr},{"search_max_m",nullptr}};
        row["qr"]["left"]["marker_id"]=base; row["qr"]["right"]["marker_id"]=base+1;
      }
    }
    Json doc={{"schema_version",2},{"revision",1},{"map_id",std::string(64,'a')},
      {"layout",{{"anchor",{{"shelf_id","A"},{"layer",1},{"point_name","origin"},
        {"point_pose",{{"x_m",0.},{"y_m",0.},{"yaw_rad",0.}}},{"camera_distance_m",.3}}},{"shelves",shelves}}}};
    customize_scene(doc);
    {std::ofstream f(dir+"/scene.warehouse.json");f<<doc.dump();}
    peer=std::make_shared<rclcpp::Node>("survey_controlled_peers");
    gate=peer->create_service<Control>("/k1muse/web/navigation/control",[this](std::shared_ptr<rmw_request_id_t> header,Control::Request::SharedPtr req) {
      const auto a=Json::parse(req->arguments);
      if(req->operation=="set_motion" && a.value("state","")=="starting" && current_stage=="settle_end") {++extra_end_legs;}
      if(req->operation=="set_motion" && a.value("state","")=="succeeded" && current_stage=="settle_end") {end_positions.push_back(-y);}
      if(req->operation=="set_motion" && a.value("state","")!="running") {vx=vy=w=0;}
      const auto respond=[this,header,id=req->request_id] {
        Control::Response r;r.operation_id=id;r.accepted=true;r.result=Json{{"stopped",true},{"odom_stamp_ns",peer->now().nanoseconds()}}.dump();gate->send_response(*header,r);
      };
      if(req->operation=="wait_stopped") {
        stop_timer=peer->create_wall_timer(std::chrono::milliseconds(60),[this,respond]{stop_timer->cancel();respond();});
      } else {respond();}
    });
    depth_service=peer->create_service<Control>("/k1muse/perception/depth/control",
      [this](Control::Request::SharedPtr req,Control::Response::SharedPtr res) {
        depth_modes.push_back(Json::parse(req->arguments).at("mode").get<std::string>());
        res->accepted=true;res->result="{}";
      });
    cv_service=peer->create_service<Toggle>("/k1muse/perception/cv/set_enabled",[this](Toggle::Request::SharedPtr req,Toggle::Response::SharedPtr r){cv=req->data;r->success=true;});
    yolo_service=peer->create_service<Toggle>("/k1muse/perception/yolo/set_enabled",[this](Toggle::Request::SharedPtr req,Toggle::Response::SharedPtr r){yolo=req->data;r->success=true;});
    nav_server=rclcpp_action::create_server<Nav>(peer,"/navigate_to_pose",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::ACCEPT;},[this](auto h) {
        const auto & p=h->get_goal()->pose.pose;x=p.position.x;y=p.position.y;a=2*std::atan2(p.orientation.z,p.orientation.w);vx=vy=w=0;
        // Emulate a real initial positioning error so the marker requires lateral alignment.
        if(gap_mode==1 && !nav_bias_used) {y+=.22;nav_bias_used=true;}
        navigation.push_back({x,y,a});
        if(fail_return && visited_b && std::hypot(x,y)<1e-6) {h->abort(std::make_shared<Nav::Result>());}
        else {if(x>.5) {visited_b=true;}h->succeed(std::make_shared<Nav::Result>());}
      });
    lift_server=rclcpp_action::create_server<Lift>(peer,"/k1muse/lift/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[this](auto h) {
        z=h->get_goal()->target_z_m;lift_targets.push_back(z);auto r=std::make_shared<Lift::Result>();r->result=3;h->succeed(r);
      });
    arm_server=rclcpp_action::create_server<Arm>(peer,"/k1muse/arm/command",
      [](const auto &,auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::REJECT;},[](auto h){
        auto r=std::make_shared<Arm::Result>();r->result=3;h->succeed(r);
      });
    arm_pub=peer->create_publisher<ArmStatus>("/k1muse/arm/status",1);lift_pub=peer->create_publisher<LiftStatus>("/k1muse/lift/status",1);
    chassis_pub=peer->create_publisher<ChassisStatus>("/k1muse/chassis/status",1);
    odom_pub=peer->create_publisher<Odom>("/odom",rclcpp::SensorDataQoS());
    camera_pub=peer->create_publisher<sensor_msgs::msg::CameraInfo>("/k1muse/front_camera/color/camera_info",rclcpp::SensorDataQoS());
    box_pub=peer->create_publisher<D2>("/k1muse/perception/detections",1);cv_pub=peer->create_publisher<std_msgs::msg::String>("/k1muse/perception/cv/observations",1);
    qr_pub=peer->create_publisher<D3>("/k1muse/perception/qr_depth/points",1);
    cmd_sub=peer->create_subscription<geometry_msgs::msg::TwistStamped>("/k1muse/task/cmd_vel",1,[this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m){
      vx=m->twist.linear.x;vy=m->twist.linear.y;w=m->twist.angular.z;
      if(current_stage=="locate_start") {max_alignment_speed=std::max(max_alignment_speed,std::hypot(vx,vy));}
      if(current_stage=="sweep" || current_stage=="settle_end") {max_sweep_speed=std::max(max_sweep_speed,std::hypot(vx,vy));}
      if(!gap_injected && std::hypot(vx,vy)>.01 &&
        ((gap_mode==1 && current_stage=="locate_start") || (gap_mode>=2 && (current_stage=="sweep" || current_stage=="settle_end")))) {
        gap_injected=true;pause_boxes_until=Clock::now()+std::chrono::milliseconds(gap_mode==3?750:1250);
      }
    });
    qr_sub=peer->create_subscription<D2>("/k1muse/perception/qr_depth/requests",1,[this](D2::ConstSharedPtr m) {
      if(m->detections.empty()) {return;}const auto & input=m->detections.front();D3 result;result.header=m->header;
      if(current_stage=="sweep" && std::hypot(vx,vy)>.01) {++moving_depth_requests;}
      if(current_stage=="settle_end" && std::hypot(vx,vy)>.01) {++depth_requests_during_endpoint_motion;}
      vision_msgs::msg::Detection3D d;d.header=m->header;d.id=input.id;d.results=input.results;
      d.bbox.center.position.x=(input.bbox.center.position.x-320)/1000;d.bbox.center.position.z=.3;
      result.detections={d};
      if(delay_endpoint && current_stage=="sweep") {delayed_points.push_back({Clock::now()+std::chrono::milliseconds(250),result});}
      else if(empty_first_depth && !empty_depth_sent) {empty_depth_sent=true;result.detections.clear();qr_pub->publish(result);}
      else {qr_pub->publish(result);}
    });
    tf=std::make_unique<tf2_ros::TransformBroadcaster>(peer);
    timer=peer->create_wall_timer(std::chrono::milliseconds(20),[this]{tick();});
    rclcpp::NodeOptions options;options.parameter_overrides({
      rclcpp::Parameter("fetch_config_file",dir+"/fetch.yaml"),rclcpp::Parameter("warehouse_config_file",dir+"/scene.warehouse.json"),
      rclcpp::Parameter("survey_config_file",dir+"/survey.yaml"),rclcpp::Parameter("drug_catalog_file",std::string(K1MUSE_MANAGER_TEST_CONFIG_DIR)+"/drug_catalog.yaml"),
      rclcpp::Parameter("inference_auto_initialize",true),rclcpp::Parameter("inference_enable_voice",false),rclcpp::Parameter("inference_enable_yolo",false)});
    manager=make_task_manager_node(options);
    clock_origin=peer->now().nanoseconds();clock_started=Clock::now();
    ASSERT_EQ(rcl_enable_ros_time_override(peer->get_clock()->get_clock_handle()),RCL_RET_OK);
    ASSERT_EQ(rcl_enable_ros_time_override(manager->get_clock()->get_clock_handle()),RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(peer->get_clock()->get_clock_handle(),clock_origin),RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(manager->get_clock()->get_clock_handle(),clock_origin),RCL_RET_OK);
    executor.add_node(peer);executor.add_node(manager);
    control=peer->create_client<Control>("/k1muse/task/control");context=peer->create_client<Control>("/k1muse/task/navigation/control");
    action=rclcpp_action::create_client<Survey>(peer,"/k1muse/task/survey");
    ASSERT_TRUE(until([this]{return action->action_server_is_ready() && context->service_is_ready() && control->service_is_ready();}));
    call(context,"suspend",{{"next_context_id","ctx"},{"expected_context_id",""},{"web_boot_id","test-web"}});
    const auto state=call(control,"inspect");
    call(context,"configure",{{"manager_instance",state.at("manager_instance")},{"context_id","ctx"},{"web_boot_id","test-web"},
      {"ready",true},{"map_id",std::string(64,'a')},{"tasks",{{"origin",{{"x",0.},{"y",0.},{"yaw",0.}}}}}});
    ASSERT_TRUE(until([this]{return call(control,"inspect").at("feedback").at("hardware_ok").get<bool>();}));
    call(control,"confirm_empty",{{"confirmed",true}});
  }
  void TearDown() override {timer.reset();stop_timer.reset();executor.remove_node(manager);executor.remove_node(peer);manager.reset();peer.reset();std::filesystem::remove_all(dir);}
  bool until(const std::function<bool()> & condition,double seconds=4) {
    const auto end=Clock::now()+std::chrono::duration<double>(seconds);
    while(Clock::now()<end) {executor.spin_some();if(condition()) {return true;}std::this_thread::sleep_for(std::chrono::milliseconds(1));}return condition();
  }
  Json call(rclcpp::Client<Control>::SharedPtr client,const std::string & op,Json args=Json::object(),bool accepted=true) {
    auto req=std::make_shared<Control::Request>();req->operation=op;req->arguments=args.dump();req->request_id=std::to_string(++sequence);
    auto future=client->async_send_request(req);const bool done=until([&]{return future.wait_for(std::chrono::seconds(0))==std::future_status::ready;});
    EXPECT_TRUE(done);if(!done) {throw std::runtime_error("RPC timeout");}const auto r=future.get();
    EXPECT_EQ(r->accepted,accepted)<<r->error;return Json::parse(r->result.empty()?"{}":r->result);
  }
  void tick() {
    while(!delayed_points.empty() && Clock::now()>=delayed_points.front().first) {
      qr_pub->publish(delayed_points.front().second);delayed_points.pop_front();
    }
    // WSL wall time can step backwards during long cross builds. Give both
    // real ROS nodes a shared monotonic synthetic sensor clock, never relax
    // production freshness/reset checks to make a test pass.
    const auto ns=clock_origin+std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-clock_started).count();
    EXPECT_EQ(rcl_set_ros_time_override(peer->get_clock()->get_clock_handle(),ns),RCL_RET_OK);
    EXPECT_EQ(rcl_set_ros_time_override(manager->get_clock()->get_clock_handle(),ns),RCL_RET_OK);
    const double dt=std::min(.05,std::chrono::duration<double>(Clock::now()-last).count());last=Clock::now();
    x+=(std::cos(a)*vx-std::sin(a)*vy)*dt;y+=(std::sin(a)*vx+std::cos(a)*vy)*dt;a+=w*dt;
    const auto now=peer->now();ArmStatus arm;arm.header.stamp=now;arm.current_x=arm.current_z=.1;
    LiftStatus lift;lift.header.stamp=now;lift.is_homed=true;lift.current_z=z;arm_pub->publish(arm);lift_pub->publish(lift);
    ChassisStatus chassis;chassis.header.stamp=now;chassis_pub->publish(chassis);
    Odom o;o.header.stamp=now;o.header.frame_id="odom";o.child_frame_id="base_link";o.pose.pose.position.x=x;o.pose.pose.position.y=y;
    o.pose.pose.orientation.z=std::sin(a/2);o.pose.pose.orientation.w=std::cos(a/2);o.twist.twist.linear.x=vx;o.twist.twist.linear.y=vy;o.twist.twist.angular.z=w;odom_pub->publish(o);
    geometry_msgs::msg::TransformStamped t;t.header.stamp=now;t.header.frame_id="map";t.child_frame_id="odom";t.transform.rotation.w=1;tf->sendTransform(t);
    history.push_back(Snapshot{now,x,y,z});
    while(history.size()>2 && (now-history.front().stamp).seconds()>1.5) {history.pop_front();}
    if(previous) {images(*previous);}previous=Snapshot{now,x,y,z};
  }
  void images(const Snapshot & p) {
    sensor_msgs::msg::CameraInfo camera;camera.header.stamp=p.stamp;camera.header.frame_id="camera_optical";
    camera.width=640;camera.height=360;camera.k={300,0,320,0,300,180,0,0,1};camera_pub->publish(camera);
    const std::string shelf=p.x>.5?"B":"A";const int layer=p.z>.2?3:1;const double progress=-p.y;
    if(cv) {
      Json markers=Json::array();
      for(const auto side:{"left","right"}) {
        const double u=320+1000*((std::string(side)=="left"?0.:.18)-progress);
        if(u<=5 || u>=635 || (missing_right && std::string(side)=="right" && layer==1)) {continue;}
        markers.push_back({{"id",(shelf=="B"?6:0)+(layer-1)*2+(std::string(side)=="right"?1:0)},
          {"corners",{{u-4,176},{u+4,176},{u+4,184},{u-4,184}}}});
      }
      const auto st=camera.header.stamp;std_msgs::msg::String m;m.data=Json{{"header",{{"frame_id","camera_optical"},{"stamp",{{"sec",st.sec},{"nanosec",st.nanosec}}}}},
        {"image_width",640},{"image_height",360},{"error",""},{"markers",markers}}.dump();cv_pub->publish(m);
    }
    if(yolo && Clock::now()>=pause_boxes_until) {
      const Snapshot * box_frame=&p;
      if(delayed_boxes) {
        box_frame=nullptr;
        for(const auto & sample:history) {
          if((p.stamp-sample.stamp).seconds()>=.65) {box_frame=&sample;}
          else {break;}
        }
        if(!box_frame) {return;}
      }
      D2 boxes;boxes.header=camera.header;boxes.header.stamp=box_frame->stamp;unsigned i=0;
      for(const double q:{-.05,.04,.07,.10,.15,.23}) {
        const double u=320+1000*(q+box_frame->y);vision_msgs::msg::Detection2D d;d.header=boxes.header;
        d.id=(raw_ids?"frame/":"")+std::to_string(i+++(gap_mode==3 && gap_injected?10:0));
        if(u<=10 || u>=630) {continue;}d.bbox.center.position.x=u;d.bbox.center.position.y=180;d.bbox.size_x=d.bbox.size_y=20;
        vision_msgs::msg::ObjectHypothesisWithPose h;
        // The extra box at 7 cm belongs to another class.
        const auto label=shelf=="A"?(layer==1?"jiujing":"ganmaoling"):(layer==1?"amoxilin":"buluofen");
        h.hypothesis.class_id=q==.07?"other":label;h.hypothesis.score=.9;d.results={h};boxes.detections.push_back(d);
      }box_pub->publish(boxes);
    }
  }
  Json run(bool missing=false,bool cancel=false,const std::string & drug="") {
    missing_right=missing;visited_b=false;
    rclcpp_action::Client<Survey>::SendGoalOptions options;
    options.feedback_callback=[this](auto,std::shared_ptr<const Survey::Feedback> f) {
      current_stage=f->stage;
      if(f->stage=="sweep") {
        const auto key=f->shelf_id+"/"+std::to_string(f->layer)+"/"+std::to_string(f->attempt);
        if(key!=last_sweep) {directions.push_back(f->direction);last_sweep=key;}
      }
    };
    Survey::Goal goal;goal.drug_name=drug;
    auto admission=action->async_send_goal(goal,options);
    EXPECT_TRUE(until([&]{return admission.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
    auto handle=admission.get();EXPECT_TRUE(bool(handle));if(!handle) {throw std::runtime_error(call(control,"inspect").dump());}
    auto result=action->async_get_result(handle);
    call(control,"inventory_get",{{"map_id",std::string(64,'a')}});
    call(control,"inventory_set",{{"map_id",std::string(64,'a')},{"shelf_id","A"},{"layer",1},{"drug","test"},{"quantity",99}},false);
    if(cancel) {action->async_cancel_goal(handle);}
    const bool done=until([&]{return result.wait_for(std::chrono::seconds(0))==std::future_status::ready;},60);
    EXPECT_TRUE(done);if(!done) {throw std::runtime_error(call(control,"inspect").dump());}
    const auto r=result.get();return {{"status",int(r.code)},{"summary",Json::parse(r.result->summary_json)}};
  }
  std::string dir,last_sweep;std::vector<std::string> directions;Json navigation=Json::array();uint64_t sequence{0};
  double x{0},y{0},a{0},z{.078},vx{0},vy{0},w{0};bool cv{false},yolo{false},missing_right{false},raw_ids{false};
  double max_alignment_speed{0},max_sweep_speed{0};
  unsigned moving_depth_requests{0},depth_requests_during_endpoint_motion{0},extra_end_legs{0};
  bool delay_endpoint{false},empty_first_depth{false},empty_depth_sent{false};
  std::deque<std::pair<Clock::time_point,D3>> delayed_points;
  std::vector<double> end_positions,lift_targets;
  bool fail_return{false},visited_b{false};
  int gap_mode{0};bool gap_injected{false},nav_bias_used{false},delayed_boxes{false};
  std::string current_stage;
  Clock::time_point pause_boxes_until{};
  std::deque<Snapshot> history;
  int64_t clock_origin{0};Clock::time_point clock_started;
  Clock::time_point last{Clock::now()};std::optional<Snapshot> previous;
  rclcpp::executors::SingleThreadedExecutor executor;rclcpp::Node::SharedPtr peer,manager;
  rclcpp::Client<Control>::SharedPtr control,context;rclcpp_action::Client<Survey>::SharedPtr action;
  rclcpp::Service<Control>::SharedPtr gate,depth_service;
  std::vector<std::string> depth_modes;rclcpp::Service<Toggle>::SharedPtr cv_service,yolo_service;
  rclcpp_action::Server<Nav>::SharedPtr nav_server;rclcpp_action::Server<Lift>::SharedPtr lift_server;
  rclcpp_action::Server<Arm>::SharedPtr arm_server;
  rclcpp::Publisher<ArmStatus>::SharedPtr arm_pub;rclcpp::Publisher<ChassisStatus>::SharedPtr chassis_pub;rclcpp::Publisher<LiftStatus>::SharedPtr lift_pub;rclcpp::Publisher<Odom>::SharedPtr odom_pub;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_pub;rclcpp::Publisher<D2>::SharedPtr box_pub;
  rclcpp::Publisher<D3>::SharedPtr qr_pub;rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cv_pub;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub;rclcpp::Subscription<D2>::SharedPtr qr_sub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf;rclcpp::TimerBase::SharedPtr timer,stop_timer;
};
class SurveySpeedTest:public SurveyPeerTest
{
  std::optional<double> sweep_override() const override {return .06;}
};
class SurveyNoRescanTest:public SurveyPeerTest
{
  unsigned rescans() const override {return 0;}
};
TEST_F(SurveyNoRescanTest, CoverageFailureFinishesAlignmentPreservesOldCountAndChangesLayer)
{
  call(control,"inventory_set",{{"map_id",std::string(64,'a')},{"shelf_id","A"},{"layer",1},{"drug","test"},{"quantity",7}});
  gap_mode=2;const auto result=run();ASSERT_TRUE(gap_injected);
  EXPECT_EQ(result.at("summary").at("completion"),"partial");
  const auto & first=result.at("summary").at("layers").at(0);
  EXPECT_EQ(first.at("reason"),"coverage_gap");EXPECT_EQ(first.at("attempts"),1);EXPECT_TRUE(first.at("quantity").is_null());
  ASSERT_FALSE(end_positions.empty());EXPECT_NEAR(end_positions.front(),.18,.006);
  EXPECT_EQ(result.at("summary").at("layers").at(2).at("quantity"),3);
  ASSERT_GE(directions.size(),2u);EXPECT_EQ(directions[1],"right_to_left");
  EXPECT_EQ(navigation.size(),3u); // A entry, B entry, return; no navigation to the next A layer.
  const auto saved=call(control,"inventory_get",{{"map_id",std::string(64,'a')}});
  const auto & rows=saved.at("layers");
  const auto it=std::find_if(rows.begin(),rows.end(),[](const auto & r) {return r.at("shelf_id")=="A" && r.at("layer")==1;});
  ASSERT_TRUE(it!=rows.end());EXPECT_EQ(it->at("quantity"),7);
  EXPECT_EQ(it->at("source"),"manual");EXPECT_EQ(it->at("last_scan").at("status"),"incomplete");
}
TEST_F(SurveySpeedTest, SweepSpeedDoesNotChangeAlignment)
{
  gap_mode=1;
  const auto result=run();
  EXPECT_EQ(result.at("summary").at("completion"),"complete")<<result.dump();
  EXPECT_GT(max_alignment_speed,.1);
  EXPECT_GT(max_sweep_speed,.04);
  EXPECT_LE(max_sweep_speed,.061);
}
TEST_F(SurveyPeerTest, SweepSpeedConfigurationValidation)
{
  auto config=load_survey_config(dir+"/survey.yaml");
  EXPECT_FALSE(config.sweep_speed);
  auto node=YAML::LoadFile(dir+"/survey.yaml");node["sweep_speed_mps"]=.06;
  {std::ofstream f(dir+"/speed.yaml");f<<node;}
  EXPECT_DOUBLE_EQ(*load_survey_config(dir+"/speed.yaml").sweep_speed,.06);
  for(const double invalid:{0.,-.01,.21}) {
    node["sweep_speed_mps"]=invalid;{std::ofstream f(dir+"/speed.yaml");f<<node;}
    EXPECT_THROW(load_survey_config(dir+"/speed.yaml"),std::runtime_error);
  }
}
TEST_F(SurveyPeerTest, CoverageDistanceIsIndependentOfPositionTolerance)
{
  const auto config=load_survey_config(dir+"/survey.yaml");
  EXPECT_DOUBLE_EQ(config.frame_gap,1.0);
  EXPECT_DOUBLE_EQ(config.frame_gap_distance,.02);
  auto node=YAML::LoadFile(dir+"/survey.yaml");
  for(const double invalid:{0.,-.01}) {
    node["max_frame_gap_distance_m"]=invalid;
    {std::ofstream f(dir+"/gap.yaml");f<<node;}
    EXPECT_THROW(load_survey_config(dir+"/gap.yaml"),std::runtime_error);
  }
  node.remove("max_frame_gap_sec");node.remove("max_frame_gap_distance_m");
  {std::ofstream f(dir+"/gap.yaml");f<<node;}
  const auto fallback=load_survey_config(dir+"/gap.yaml");
  EXPECT_DOUBLE_EQ(fallback.frame_gap,1.0);
  EXPECT_DOUBLE_EQ(fallback.frame_gap_distance,.02);
}
TEST_F(SurveyPeerTest, AlignmentGapDiscardsEvidenceAndReestablishesBoundary)
{
  gap_mode=1;
  const auto result=run();
  ASSERT_TRUE(gap_injected);
  EXPECT_EQ(result.at("status"),int(Code::SUCCEEDED));
  EXPECT_EQ(result.at("summary").at("completion"),"complete")<<result.dump();
  for(const auto & row:result.at("summary").at("layers")) {
    if(row.at("shelf_id")=="A" && row.at("layer")==1) {
      EXPECT_EQ(row.at("attempts"),1);EXPECT_EQ(row.at("quantity"),3);
    }
  }
}
TEST_F(SurveyPeerTest, SweepGapStillRequiresRescan)
{
  gap_mode=2;
  const auto result=run();
  ASSERT_TRUE(gap_injected);
  ASSERT_FALSE(end_positions.empty());
  EXPECT_NEAR(end_positions.front(),.18,.006); // First attempt still reaches the depth target.
  EXPECT_EQ(result.at("status"),int(Code::SUCCEEDED));
  for(const auto & row:result.at("summary").at("layers")) {
    if(row.at("shelf_id")=="A" && row.at("layer")==1) {
      EXPECT_EQ(row.at("attempts"),2)<<result.dump();
      EXPECT_EQ(row.at("quantity"),3)<<result.dump();
    }
  }
}
TEST_F(SurveyPeerTest, SingleDepthTargetUsesSourcePoseAndRechecksOnlyAfterStop)
{
  delay_endpoint=true;empty_first_depth=true;
  const auto result=run();
  EXPECT_EQ(result.at("summary").at("completion"),"complete")<<result.dump();
  EXPECT_TRUE(empty_depth_sent);
  EXPECT_GE(moving_depth_requests,4u);
  EXPECT_EQ(depth_requests_during_endpoint_motion,0u);
  EXPECT_EQ(extra_end_legs,0u);
  ASSERT_FALSE(end_positions.empty());EXPECT_NEAR(end_positions.front(),.18,.006);
  for(const auto & row:result.at("summary").at("layers")) {
    if(row.at("drug")!="") {EXPECT_EQ(row.at("quantity"),3)<<row.dump();}
  }
}
TEST_F(SurveyPeerTest, SubsecondGapAndNewTrackerIdsKeepTheSameCount)
{
  gap_mode=3;const auto result=run();ASSERT_TRUE(gap_injected);
  EXPECT_EQ(result.at("summary").at("completion"),"complete")<<result.dump();
  for(const auto & row:result.at("summary").at("layers")) {
    if(row.at("drug")!="") {EXPECT_EQ(row.at("attempts"),1);EXPECT_EQ(row.at("quantity"),3);}
  }
}
TEST_F(SurveyPeerTest, ContinuousFramesWithDelayedDeliveryRemainUsable)
{
  delayed_boxes=true;
  const auto result=run();
  EXPECT_EQ(result.at("status"),int(Code::SUCCEEDED));
  EXPECT_EQ(result.at("summary").at("completion"),"complete")<<result.dump();
  for(const auto & row:result.at("summary").at("layers")) {
    if(row.at("drug")!="") {EXPECT_EQ(row.at("quantity"),3)<<result.dump();}
  }
}
TEST_F(SurveyPeerTest, SnakeCountPartialRecoveryAndCancel)
{
  const auto complete=run();EXPECT_EQ(complete.at("status"),int(Code::SUCCEEDED));
  EXPECT_EQ(complete.at("summary").at("completion"),"complete")<<complete.dump();
  for(const auto & row:complete.at("summary").at("layers")) {
    if(row.at("drug")=="") {EXPECT_EQ(row.at("status"),"skipped");}
    else {EXPECT_EQ(row.at("quantity"),3)<<row.dump();}
  }
  EXPECT_EQ(directions,(std::vector<std::string>{"left_to_right","right_to_left","left_to_right","right_to_left"}));
  raw_ids=true;EXPECT_EQ(run().at("status"),int(Code::ABORTED));raw_ids=false;
  const auto partial=run(true);EXPECT_EQ(partial.at("status"),int(Code::SUCCEEDED));
  EXPECT_EQ(partial.at("summary").at("completion"),"partial");EXPECT_EQ(partial.at("summary").at("return_status"),"succeeded");
  const auto saved=call(control,"inventory_get",{{"map_id",std::string(64,'a')}});
  for(const auto & row:saved.at("layers")) {if(row.at("drug")!="") {EXPECT_EQ(row.at("quantity"),3)<<row.dump();}}
  fail_return=true;const auto failed_return=run();fail_return=false;
  EXPECT_EQ(failed_return.at("status"),int(Code::ABORTED));EXPECT_EQ(failed_return.at("summary").at("return_status"),"failed");
  for(const auto & row:failed_return.at("summary").at("layers")) {if(row.at("drug")!="") {EXPECT_EQ(row.at("quantity"),3);}}
  EXPECT_EQ(run(false,true).at("status"),int(Code::CANCELED));
  const auto path=std::getenv("K1MUSE_TEST_ARTIFACT_DIR");if(path) {
    std::ofstream f(std::string(path)+"/survey-peer-results.json");
    f<<Json{{"complete",complete},{"partial",partial},{"return_failure",failed_return},{"inventory",saved},{"navigation",navigation}}.dump(2);
  }
}

class SurveyScopeTest:public SurveyPeerTest
{
protected:
  void customize_scene(Json & doc) const override {
    for(auto & shelf:doc["layout"]["shelves"]) {
      for(auto & level:shelf["levels"]) {
        if(level["drug"]=="") {continue;}
        level["drug"]=(shelf["id"]=="A" && level["layer"]==1)?"other":"target";
      }
      if(shelf["id"]=="A") {
        for(auto & level:shelf["levels"]) {
          if(level["layer"]==2) {level["drug"]="blocked";level["qr"]["left"].erase("marker_id");}
        }
      }
    }
  }
  Json inventory() {return call(control,"inventory_get",{{"map_id",std::string(64,'a')}});}
  Json row(const Json & state,const std::string & shelf,int layer) {
    for(const auto & r:state.at("layers")) {if(r.at("shelf_id")==shelf && r.at("layer")==layer) {return r;}}
    throw std::runtime_error("inventory row missing");
  }
};
TEST_F(SurveyScopeTest, SelectedDrugUsesAllLocationsAndPreservesUnselectedMetadata)
{
  for(const auto & item:std::vector<std::pair<int,std::string>>{{1,"other"},{2,"blocked"}}) {
    call(control,"inventory_set",{{"map_id",std::string(64,'a')},{"shelf_id","A"},
      {"layer",item.first},{"drug",item.second},{"quantity",7}});
  }
  const auto before=inventory();
  const auto result=run(false,false,"target");const auto & summary=result.at("summary");
  EXPECT_EQ(result.at("status"),int(Code::SUCCEEDED));EXPECT_EQ(summary.at("completion"),"complete")<<result.dump();
  EXPECT_EQ(summary.at("drug_name"),"target");EXPECT_EQ(summary.at("return_status"),"succeeded");
  const auto & rows=summary.at("layers");ASSERT_EQ(rows.size(),3u);
  EXPECT_EQ(rows[0].at("shelf_id"),"A");EXPECT_EQ(rows[0].at("layer"),3);
  EXPECT_EQ(rows[1].at("shelf_id"),"B");EXPECT_EQ(rows[1].at("layer"),1);
  EXPECT_EQ(rows[2].at("shelf_id"),"B");EXPECT_EQ(rows[2].at("layer"),3);
  for(const auto & r:rows) {EXPECT_EQ(r.at("drug"),"target");EXPECT_EQ(r.at("quantity"),3);}
  EXPECT_EQ(directions,(std::vector<std::string>{"left_to_right","left_to_right","right_to_left"}));
  EXPECT_EQ(navigation.size(),3u);
  for(const double lift:lift_targets) {EXPECT_GT(std::abs(lift-.178),.001);}
  const auto after=inventory();
  EXPECT_EQ(row(before,"A",1),row(after,"A",1));EXPECT_EQ(row(before,"A",2),row(after,"A",2));
  const auto canceled=run(false,true,"target");EXPECT_EQ(canceled.at("status"),int(Code::CANCELED));
  EXPECT_EQ(canceled.at("summary").at("layers").size(),3u);
}
TEST_F(SurveyScopeTest, UnknownAndUnscannableDrugRejectWithoutMotionOrInventoryChanges)
{
  const auto before=inventory();
  for(const auto & drug:{"unknown","   ","blocked"}) {
    Survey::Goal goal;goal.drug_name=drug;auto sent=action->async_send_goal(goal);
    ASSERT_TRUE(until([&]{return sent.wait_for(std::chrono::seconds(0))==std::future_status::ready;}));
    EXPECT_FALSE(sent.get());
    const auto inspect=call(control,"inspect");
    EXPECT_EQ(inspect.at("survey").at("last_survey_rejection").at("reason"),
      std::string(drug)=="blocked"?"no_scannable_layers":"survey_drug_not_found");
    EXPECT_FALSE(inspect.at("busy").get<bool>());
  }
  EXPECT_TRUE(navigation.empty());EXPECT_TRUE(lift_targets.empty());EXPECT_EQ(before,inventory());
  const auto result=run(false,false,"other");EXPECT_EQ(result.at("summary").at("layers").size(),1u);
  EXPECT_EQ(result.at("summary").at("layers")[0].at("layer"),1);
}
class SurveyScopePartialTest:public SurveyScopeTest
{
  void customize_scene(Json & doc) const override {
    SurveyScopeTest::customize_scene(doc);
    for(auto & shelf:doc["layout"]["shelves"]) {
      if(shelf["id"]=="A") {for(auto & level:shelf["levels"]) {
        if(level["layer"]==3) {level["qr"]["left"].erase("marker_id");}
      }}
    }
  }
};
TEST_F(SurveyScopePartialTest, IncompleteSelectedLayerRetainsOldCountAndContinuesOnlyTargets)
{
  call(control,"inventory_set",{{"map_id",std::string(64,'a')},{"shelf_id","A"},{"layer",3},{"drug","target"},{"quantity",7}});
  const auto result=run(false,false,"target");const auto & summary=result.at("summary");
  EXPECT_EQ(summary.at("completion"),"partial");EXPECT_EQ(summary.at("return_status"),"succeeded");
  const auto & rows=summary.at("layers");ASSERT_EQ(rows.size(),3u);
  EXPECT_EQ(rows[0].at("status"),"incomplete");EXPECT_EQ(rows[0].at("attempts"),0);
  EXPECT_TRUE(rows[0].at("quantity").is_null());EXPECT_EQ(rows[1].at("quantity"),3);EXPECT_EQ(rows[2].at("quantity"),3);
  const auto saved=row(inventory(),"A",3);EXPECT_EQ(saved.at("quantity"),7);EXPECT_EQ(saved.at("source"),"manual");
  EXPECT_EQ(navigation.size(),2u);
}
