#include "k1muse_manager/warehouse_config.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <fstream>
#include <stdexcept>

using namespace k1muse_manager;
using Json = nlohmann::json;
namespace
{
Json fixture()
{
  std::ifstream file(K1MUSE_WAREHOUSE_FIXTURE);
  return Json::parse(file);
}
WarehouseInputs inputs()
{
  WarehouseInputs result;
  const auto json = fixture().at("inputs");
  result.camera_xy_in_base_m = json.at("camera_xy_in_base_m").get<std::array<double, 2>>();
  result.lift_zero_height_m = json.at("lift_zero_height_m").get<double>();
  result.observation_distance_m = json.at("observation_distance_m");
  result.front = {json["front"]["calibrated"], json["front"]["observation_drop_m"].get<double>()};
  result.top = {json["top"]["calibrated"], json["top"]["observation_drop_m"].get<double>()};
  for (const auto & name : json.at("canonical_drugs")) {result.canonical_drugs.insert(name.get<std::string>());}
  return result;
}
WarehousePose pose(const Json & value)
{
  return {value.at("x_m"), value.at("y_m"), value.at("yaw_rad")};
}
void near_pose(const WarehousePose & actual, const Json & expected)
{
  EXPECT_NEAR(actual.x_m, expected.at("x_m").get<double>(), 1e-10);
  EXPECT_NEAR(actual.y_m, expected.at("y_m").get<double>(), 1e-10);
  EXPECT_NEAR(warehouse_wrap(actual.yaw_rad - expected.at("yaw_rad").get<double>()), 0, 1e-10);
}
bool reason(const WarehouseTarget & target, const std::string & value)
{
  return std::find(target.unavailable_reasons.begin(), target.unavailable_reasons.end(), value) !=
         target.unavailable_reasons.end();
}
}  // namespace

TEST(Warehouse, SharedCoordinateFixtures)
{
  const auto data = fixture();
  for (const auto & c : data.at("cases")) {
    SCOPED_TRACE(c.at("name").get<std::string>());
    auto document = parse_warehouse_document(data.at("document").dump());
    auto context = inputs();
    document.anchor->point_pose = pose(c.at("anchor_point"));
    document.shelves[0].pose = pose(c.at("anchor_layout"));
    document.shelves[1].pose = pose(c.at("other_layout"));
    context.camera_xy_in_base_m = c.at("camera_xy").get<std::array<double, 2>>();
    context.observation_distance_m = c.at("observation_distance_m");
    near_pose(warehouse_layout_to_map(document.shelves[0], *document.shelves[0].levels[0].left_qr,
      *document.anchor, *context.camera_xy_in_base_m), c.at("expected_transform"));
    const auto table = build_warehouse_table(document, context);
    ASSERT_EQ(table.targets.size(), 3u);
    for (std::size_t i = 0; i < table.targets.size(); ++i) {
      const auto & target = table.targets[i];
      EXPECT_TRUE(target.executable());
      ASSERT_TRUE(target.observation_pose);
      near_pose(*target.observation_pose, c.at("expected_goals")[i]);
    }
    ASSERT_TRUE(table.targets[0].initial_lift_z_m);
    EXPECT_NEAR(*table.targets[0].initial_lift_z_m, .028, 1e-12);
    EXPECT_NEAR(*table.targets[1].initial_lift_z_m, .328, 1e-12);
    ASSERT_NE(table.select("酒精"), nullptr);
    EXPECT_EQ(table.select("酒精")->shelf_id, "A");
    EXPECT_EQ(table.select("missing"), nullptr);
  }
  constexpr double pi = 3.14159265358979323846;
  EXPECT_DOUBLE_EQ(warehouse_wrap(pi), -pi);
}

TEST(Warehouse, SharedInvalidDocuments)
{
  const auto data = fixture();
  for (const auto & c : data.at("invalid_cases")) {
    SCOPED_TRACE(c.at("name").get<std::string>());
    auto document = data.at("document");
    document[Json::json_pointer(c.at("pointer").get<std::string>())] = c.at("value");
    EXPECT_THROW(parse_warehouse_document(document.dump()), std::invalid_argument);
  }
  for (const auto & text : data.at("invalid_json")) {
    EXPECT_THROW(parse_warehouse_document(text.get<std::string>()), std::invalid_argument);
  }
  auto text = data.at("document").dump();
  const auto at = text.find("\"revision\":1");
  text.replace(at, std::string("\"revision\":1").size(), "\"revision\":1,\"revision\":2");
  EXPECT_THROW(parse_warehouse_document(text), std::invalid_argument);
  text = data.at("document").dump();
  text.replace(text.find("\"x_m\":1"), std::string("\"x_m\":1").size(), "\"x_m\":1,\"\\u0078_m\":1");
  EXPECT_THROW(parse_warehouse_document(text), std::invalid_argument);
  text = data.at("document").dump();
  text.replace(text.find("\"revision\":1"), std::string("\"revision\":1").size(), "\"revision\":1e999");
  EXPECT_THROW(parse_warehouse_document(text), std::invalid_argument);
}

TEST(Warehouse, SurveyUsesLevelLabels)
{
  auto source = fixture().at("document");
  auto & levels = source["layout"]["shelves"][0]["levels"];
  levels[0]["fetch"]["class_id"] = "jiujing";
  levels[1]["fetch"]["class_id"] = nullptr;
  const auto document = parse_warehouse_document(source.dump());
  const auto rows = build_survey_layers(document, inputs(), "red_box");
  ASSERT_GE(rows.size(), 2u);
  EXPECT_EQ(rows[0].class_id, "jiujing");
  EXPECT_EQ(rows[1].class_id, "red_box");
  const auto missing = build_survey_layers(document, inputs());
  EXPECT_FALSE(missing[1].scannable());
  const auto & reasons = missing[1].unavailable_reasons;
  EXPECT_NE(std::find(reasons.begin(), reasons.end(), "class_id_unconfigured"), reasons.end());
}

TEST(Warehouse, IncompleteModelsAndStableIdentity)
{
  auto source = fixture().at("document");
  source["layout"]["shelves"][0]["levels"][0]["fetch"]["class_id"] = nullptr;
  auto document = parse_warehouse_document(source.dump());
  auto table = build_warehouse_table(document, inputs());
  EXPECT_TRUE(reason(table.targets[0], "class_id_unconfigured"));
  ASSERT_NE(table.select("酒精"), nullptr);
  EXPECT_EQ(table.select("酒精")->shelf_id, "Rack-2");
  source["layout"]["anchor"] = nullptr;
  auto & levels = source["layout"]["shelves"][0]["levels"];
  levels.erase(levels.begin());
  levels[0]["fetch"] = nullptr;
  levels[0]["qr"] = {{"left",nullptr},{"right",nullptr}};
  document = parse_warehouse_document(source.dump());
  EXPECT_EQ(document.shelves[0].levels[0].layer, 12);
  table = build_warehouse_table(document, inputs());
  EXPECT_TRUE(reason(table.targets[0], "left_qr_unconfigured"));
  EXPECT_TRUE(reason(table.targets[0], "fetch_unconfigured"));
  EXPECT_TRUE(reason(table.targets[0], "anchor_unconfigured"));
  EXPECT_EQ(table.select("酒精"), nullptr);
}

TEST(Warehouse, CalibrationAndReachabilityArePerTarget)
{
  auto document = parse_warehouse_document(fixture().at("document").dump());
  auto context = inputs();
  document.shelves[0].levels[0].height_m = .1;
  document.shelves[0].levels[1].fetch->grasp = "top";
  document.shelves[1].levels[0].drug = "未知药";
  auto table = build_warehouse_table(document, context);
  EXPECT_TRUE(reason(table.targets[0], "lift_unreachable"));
  EXPECT_TRUE(reason(table.targets[1], "grasp_uncalibrated"));
  EXPECT_TRUE(reason(table.targets[2], "unknown_drug"));
  EXPECT_NEAR(*table.targets[1].initial_lift_z_m, .298, 1e-12);
  context.camera_xy_in_base_m.reset();
  context.lift_zero_height_m.reset();
  table = build_warehouse_table(document, context);
  EXPECT_FALSE(table.targets[0].observation_pose);
  EXPECT_TRUE(reason(table.targets[0], "camera_geometry_unconfigured"));
  EXPECT_TRUE(reason(table.targets[0], "lift_geometry_unconfigured"));
  EXPECT_LT(warehouse_initial_lift(.1, .05, .222), .020);
}

TEST(Warehouse, RightMarkerRequiredButNotUsedForNavigationAnchor)
{
  auto document = parse_warehouse_document(fixture().at("document").dump());
  auto table = build_warehouse_table(document, inputs());
  ASSERT_TRUE(table.targets[0].executable());
  const auto observation = *table.targets[0].observation_pose;
  document.shelves[0].levels[0].right_qr.reset();
  table = build_warehouse_table(document, inputs());
  EXPECT_FALSE(table.targets[0].executable());
  EXPECT_TRUE(reason(table.targets[0], "right_qr_unconfigured"));
  ASSERT_TRUE(table.targets[0].observation_pose);
  EXPECT_DOUBLE_EQ(table.targets[0].observation_pose->x_m, observation.x_m);
  EXPECT_DOUBLE_EQ(table.targets[0].observation_pose->y_m, observation.y_m);
}

TEST(Warehouse, MarkerIdentityDoesNotGateMarkerlessSelection)
{
  auto json = fixture().at("document");
  auto & levels = json["layout"]["shelves"][0]["levels"];
  levels[0]["qr"]["left"]["marker_id"] = 0;
  levels[0]["qr"]["right"]["marker_id"] = 49;
  auto document = parse_warehouse_document(json.dump());
  auto table = build_warehouse_table(document, inputs());
  ASSERT_NE(table.select("酒精", true), nullptr);
  EXPECT_EQ(table.select("酒精", true)->left_marker_id, 0);
  levels[1]["qr"]["left"]["marker_id"] = 0;
  document = parse_warehouse_document(json.dump());
  table = build_warehouse_table(document, inputs());
  ASSERT_NE(table.select("酒精"), nullptr);
  EXPECT_FALSE(table.targets[0].markers_available());
  EXPECT_EQ(table.select("酒精", true), nullptr);
  const auto survey = build_survey_layers(document, inputs());
  const auto found = std::find_if(survey.begin(), survey.end(), [](const auto & row) {return row.shelf_id == "A" && row.layer == 1;});
  ASSERT_NE(found, survey.end()); EXPECT_FALSE(found->scannable());
  levels[0]["qr"]["left"]["marker_id"] = true;
  EXPECT_THROW(parse_warehouse_document(json.dump()), std::invalid_argument);
  levels[0]["qr"]["left"]["marker_id"] = 50;
  EXPECT_THROW(parse_warehouse_document(json.dump()), std::invalid_argument);
}

TEST(Warehouse, TopSelectionAndObservationHeightUseNewLiftTravel)
{
  auto doc=parse_warehouse_document(fixture().at("document").dump());auto config=inputs();
  auto & level=doc.shelves.front().levels.front();level.height_m=.30;config.lift_zero_height_m=.296;
  // Compare the two grasp modes at the same observation height near minimum travel.
  config.front.observation_drop_m=0;config.top.observation_drop_m=0;config.top.calibrated=true;
  const auto name=level.drug;ASSERT_TRUE(level.fetch);level.fetch->grasp="front";
  auto table=build_warehouse_table(doc,config);
  EXPECT_FALSE(table.select(name,false,"top"));
  EXPECT_NE(table.select(name,false,"front"),nullptr);
  level.fetch->grasp="top";table=build_warehouse_table(doc,config);
  // The same drug also has a front-grasp location on the second shelf.
  const auto * alternate=table.select(name,false,"front");
  ASSERT_NE(alternate,nullptr);
  EXPECT_EQ(alternate->shelf_id,doc.shelves.at(1).id);
  EXPECT_EQ(alternate->layer,doc.shelves.at(1).levels.front().layer);
  const auto * target=table.select(name,false,"top");ASSERT_TRUE(target);ASSERT_TRUE(target->initial_lift_z_m);
  EXPECT_DOUBLE_EQ(*target->initial_lift_z_m,.005);
  level.height_m=.290;table=build_warehouse_table(doc,config);
  EXPECT_TRUE(reason(table.targets.front(),"lift_unreachable"));
}
