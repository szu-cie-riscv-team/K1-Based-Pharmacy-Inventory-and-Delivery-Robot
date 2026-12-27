#include "k1muse_manager/task_manager_node_impl.hpp"
#include "k1muse_perception/ocr_text.hpp"
#include <gtest/gtest.h>

namespace k1muse_manager
{
// No models, hardware, Action server peers or motion commands are used.
class OcrDiagnosticTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("enable_ocr", true)});
    manager = std::make_shared<TaskManagerNode>(options);
    manager->ocr_keywords_ = {{"布洛芬胶囊", {"布洛芬"}}, {"布洛芬片", {"布洛芬"}}, {"酒精", {"酒精", "乙醇"}}};
    select_task("current");
  }
  void select_task(const std::string & id)
  {
    manager->active_ = std::make_shared<TaskManagerNode::Active>();
    auto & t = *manager->active_;
    t.id = id; t.is_fetch = true; t.drug = "布洛芬胶囊"; t.target.shelf_id = "A"; t.target.layer = 1;
    t.phase = TaskManagerNode::Phase::Align; t.pending = TaskManagerNode::Pending::Arm;
    t.locked_id = "2"; t.fetched_quantity = 1;
  }
  Json record(const std::string & id = "2", const std::string & task = "current")
  {
    return {{"task_id",task},{"mode","fetch"},{"shelf_id","A"},{"layer",1},{"attempt",0},
      {"target_id",id},{"expected_drug","布洛芬胶囊"},{"status","completed"},
      {"error",""},{"matched_keyword",""},{"texts",Json::array()}};
  }
  Json submit(const std::vector<std::string> & texts, const std::string & error = "")
  {
    auto row = record();
    manager->active_->ocr = Json::array({row});
    row["error"] = error; row["status"] = error.empty() ? "completed" : "unavailable";
    for (const auto & text : texts) {row["texts"].push_back({{"raw_text",text},{"rec_score",.9}});}
    manager->on_ocr(row); unchanged(); return manager->active_->ocr.at(0);
  }
  void unchanged()
  {
    const auto & t = *manager->active_;
    EXPECT_EQ(t.phase, TaskManagerNode::Phase::Align);
    EXPECT_EQ(t.pending, TaskManagerNode::Pending::Arm);
    EXPECT_EQ(t.locked_id,"2"); EXPECT_EQ(t.fetched_quantity,1);
    EXPECT_TRUE(t.error.empty()); EXPECT_FALSE(t.cancel);
  }
  void late_result()
  {
    auto old = record("7", "old");
    manager->last_result_ = {{"task_id","old"},{"status","succeeded"},{"ocr",Json::array({old})}};
    manager->active_->ocr = Json::array({record()});
    old["texts"].push_back({{"raw_text","布洛芬"},{"rec_score",.9}});
    manager->on_ocr(old);
    EXPECT_EQ(manager->last_result_["ocr"][0]["diagnosis"],"matched");
    EXPECT_EQ(manager->last_result_["status"],"succeeded");
    EXPECT_FALSE(manager->active_->ocr[0].contains("diagnosis")); unchanged();
    select_task("newer"); manager->last_result_ = {{"task_id","another"}};
    manager->on_ocr(old); EXPECT_TRUE(manager->active_->ocr.empty());
    EXPECT_FALSE(manager->last_result_.contains("ocr")); unchanged();
  }
  void admission()
  {
    // An unavailable component is recorded once and cannot take Pending::Arm.
    manager->observe_ocr({"10","2","1"});
    manager->observe_ocr({"2","10"});
    const auto & rows = manager->active_->ocr;
    ASSERT_EQ(rows.size(),3u);
    EXPECT_EQ(rows[0]["target_id"],"1"); EXPECT_EQ(rows[1]["target_id"],"2"); EXPECT_EQ(rows[2]["target_id"],"10");
    for (const auto & row : rows) {EXPECT_EQ(row["diagnosis"],"unavailable");}
    unchanged();
  }
  std::shared_ptr<TaskManagerNode> manager;
};

TEST_F(OcrDiagnosticTest, SharedIngredientConfirmsWithoutDosageFormConflict)
{
  EXPECT_EQ(submit({"布 洛芬胶囊"})["diagnosis"],"matched");
  EXPECT_EQ(submit({"酒精"})["diagnosis"],"suspected_mismatch");
  EXPECT_EQ(submit({"布洛芬","酒精"})["diagnosis"],"text_conflict");
  EXPECT_EQ(submit({"品牌介绍"})["diagnosis"],"unconfirmed");
  EXPECT_EQ(submit({})["diagnosis"],"unconfirmed");
  EXPECT_EQ(submit({},"model unavailable")["diagnosis"],"unavailable");
}
TEST_F(OcrDiagnosticTest, LateResultNeverChangesAnotherTaskOrItsTerminalState) {late_result();}
TEST_F(OcrDiagnosticTest, AdmissionIsOncePerIdAndDoesNotWaitForOcr) {admission();}
TEST(DrugCatalog, OcrKeywordsAreOptionalAndNeverEnterVoiceSnapshot)
{
  const auto drugs=parse_drug_catalog({{"drugs",Json::array({
    {{"name","布洛芬胶囊"},{"aliases",{"芬必得"}},{"ocr_keywords",{" 布洛芬 ","布洛芬"}}},
    {{"name","布洛芬片"},{"ocr_keywords",{"布洛芬"}}},
    {{"name","酒精"},{"ocr_keywords",123}}
  })}});
  ASSERT_EQ(drugs.size(),3u);
  ASSERT_TRUE(drugs[0].ocr_keywords);
  EXPECT_EQ(*drugs[0].ocr_keywords,(std::vector<std::string>{"布洛芬"}));
  EXPECT_FALSE(drugs[2].ocr_error.empty());
  const auto voice=drug_catalog_json(drugs,false);
  EXPECT_EQ(voice[2]["name"],"酒精");
  for(const auto & row:voice) {EXPECT_FALSE(row.contains("ocr_keywords"));}
  EXPECT_EQ(drug_catalog_json(drugs)[1]["ocr_keywords"],Json::array({"布洛芬"}));
}

TEST(OcrText, FullWidthAndWhitespaceDoNotChangeKeywordMatching)
{
  EXPECT_EQ(k1muse_perception::normalize_ocr_text("布　洛 芬\n ２００ｍｇ"),"布洛芬200mg");
}
}  // namespace k1muse_manager
