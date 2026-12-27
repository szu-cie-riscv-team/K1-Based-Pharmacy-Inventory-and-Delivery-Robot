#include <gtest/gtest.h>
#include "k1muse_manager/survey_counter.hpp"
#include "k1muse_manager/inventory_store.hpp"
#include <filesystem>
#include <fstream>
#include <cstdlib>
#include <unistd.h>

using namespace k1muse_manager;
namespace
{
void boundaries(ShelfCounter & c) {c.set_boundary(true,0);c.set_boundary(false,1);}
}
TEST(SurveyCounter, ReassociatesAfterAnEmptyFrameAndKeepsNearbyBoxesSeparate)
{
  ShelfCounter c;
  c.reset(2,.02);
  boundaries(c);
  c.observe_boxes(100,{.100});
  c.observe_boxes(200,{});
  c.observe_boxes(300,{.106,.117});
  EXPECT_EQ(c.provisional_count(),1);
  c.observe_boxes(400,{.118,.108});
  const auto result=c.finalize();
  EXPECT_TRUE(result.complete);
  EXPECT_EQ(result.quantity,2);
}
TEST(SurveyCounter, IgnoresDuplicateOrOlderFramesAndDoesNotFailForASingleObservation)
{
  ShelfCounter c;
  c.reset(2,.02);
  boundaries(c);
  c.observe_boxes(100,{});
  EXPECT_EQ(c.finalize().quantity,0);
  c.observe_boxes(200,{.5});
  c.observe_boxes(200,{.5});
  c.observe_boxes(150,{.5});
  EXPECT_TRUE(c.finalize().complete);
  EXPECT_EQ(c.finalize().quantity,0);
  c.observe_boxes(300,{.51});
  EXPECT_EQ(c.finalize().quantity,1);
}
TEST(SurveyCounter, FixedAnchorDoesNotDriftWithSuccessiveMatches)
{
  ShelfCounter c;
  c.reset(2,.02);
  boundaries(c);
  c.observe_boxes(100,{.1});
  c.observe_boxes(200,{.117});
  c.observe_boxes(300,{.134});
  c.observe_boxes(400,{.137});
  EXPECT_EQ(c.finalize().quantity,2);
}
TEST(SurveyCounter, ReverseOrderUsesTheSameStrictBounds)
{
  ShelfCounter c;
  c.reset(2,.02);
  c.set_boundary(false,1);
  c.observe_boxes(100,{1.1,1.,.94});
  c.observe_boxes(200,{.94,1.,1.1});
  c.observe_boxes(300,{.06,0.,-.1});
  c.observe_boxes(400,{-.1,0.,.06});
  EXPECT_EQ(c.provisional_count(),4);
  EXPECT_EQ(c.finalize().reason,"boundary_missing");
  c.set_boundary(true,0);
  EXPECT_EQ(c.finalize().quantity,2);
  c.set_boundary(true,2);
  EXPECT_EQ(c.finalize().reason,"boundary_order");
}
TEST(SurveyCounter, ResetClearsEvidenceAndSourceStamp)
{
  ShelfCounter c;
  c.reset(2,.02);
  boundaries(c);
  c.observe_boxes(100,{.3});
  c.observe_boxes(200,{.3});
  EXPECT_EQ(c.finalize().quantity,1);
  c.reset(2,.02);
  EXPECT_EQ(c.finalize().reason,"boundary_missing");
  boundaries(c);
  c.observe_boxes(100,{.4});
  EXPECT_EQ(c.finalize().quantity,0);
  c.observe_boxes(200,{.4});
  EXPECT_EQ(c.finalize().quantity,1);
}
class InventoryTest:public ::testing::Test
{
protected:
  using Json=nlohmann::json;
  void SetUp() override {
    const auto base=std::getenv("K1MUSE_TEST_ARTIFACT_DIR");std::string p=std::string(base?base:"/tmp")+"/inventory-XXXXXX";
    ASSERT_NE(mkdtemp(p.data()),nullptr);directory=p;path=p+"/sample.warehouse.json";
    warehouse.map_id=std::string(64,'a');warehouse.revision=7;
    WarehouseTarget t;t.shelf_id="A";t.layer=1;t.drug="drug";warehouse.targets={t};
    store.load_inventory(path,warehouse);
  }
  void TearDown() override {std::filesystem::permissions(directory,std::filesystem::perms::owner_all);std::filesystem::remove_all(directory);}
  Json first() {return store.inventory_state(warehouse).at("layers").at(0);}
  WarehouseTable warehouse;InventoryStore store;std::string directory,path;
};
TEST_F(InventoryTest, UnknownIsNotZeroAndFetchDoesNotCreateFile)
{EXPECT_TRUE(first().at("quantity").is_null());store.apply_fetch_inventory_delta(warehouse.targets[0]);EXPECT_FALSE(std::filesystem::exists(directory+"/sample.inventory.json"));}
TEST_F(InventoryTest, FailedScanPreservesQuantityAndPhysicalTimestamp)
{
  store.commit_scan_layer("A",1,"drug",4);const auto before=first();store.record_incomplete_layer("A",1,"drug","coverage_gap");
  EXPECT_EQ(first().at("quantity"),4);EXPECT_EQ(first().at("observed_at"),before.at("observed_at"));EXPECT_EQ(first().at("source"),"scan");
  EXPECT_EQ(first().at("last_scan").at("status"),"incomplete");
}
TEST_F(InventoryTest, ManualAndFetchDoNotInventNewObservation)
{
  store.commit_scan_layer("A",1,"drug",4);const auto time=first().at("observed_at");
  store.set_inventory_quantity("A",1,"drug",3);store.apply_fetch_inventory_delta(warehouse.targets[0]);
  EXPECT_EQ(first().at("quantity"),2);EXPECT_EQ(first().at("observed_at"),time);EXPECT_EQ(first().at("source"),"fetch");
  store.set_inventory_quantity("A",1,"drug",0);store.apply_fetch_inventory_delta(warehouse.targets[0]);EXPECT_EQ(first().at("quantity"),0);
}
TEST_F(InventoryTest, ChangedDrugAndMapCannotInheritQuantity)
{
  store.commit_scan_layer("A",1,"drug",4);warehouse.targets[0].drug="new";EXPECT_TRUE(first().at("quantity").is_null());
  store.record_incomplete_layer("A",1,"new","qr_missing");EXPECT_TRUE(first().at("quantity").is_null());
  warehouse.map_id=std::string(64,'b');store.load_inventory(path,warehouse);EXPECT_FALSE(store.error().empty());
}
TEST_F(InventoryTest, RevisionIsPerLayerAndFetchDoesNotRelabelIt)
{
  store.commit_scan_layer("A",1,"drug",4);warehouse.revision=8;store.load_inventory(path,warehouse);
  store.apply_fetch_inventory_delta(warehouse.targets[0]);EXPECT_EQ(first().at("warehouse_revision"),7);EXPECT_EQ(first().at("stale"),true);
  store.set_inventory_quantity("A",1,"drug",3);EXPECT_EQ(first().at("warehouse_revision"),8);EXPECT_EQ(first().at("stale"),false);
}
TEST_F(InventoryTest, CorruptFileIsRetainedAndDoesNotPreventMemoryUpdates)
{
  {std::ofstream file(directory+"/sample.inventory.json");file<<"broken";}
  store.load_inventory(path,warehouse);const auto r=store.set_inventory_quantity("A",1,"drug",9);
  EXPECT_EQ(first().at("quantity"),9);EXPECT_FALSE(r.at("persisted").get<bool>());
  std::ifstream file(directory+"/sample.inventory.json");std::string text;file>>text;EXPECT_EQ(text,"broken");
}
TEST_F(InventoryTest, WriteFailureRetainsOldFileAndNextRealUpdateSavesDirtyMemory)
{
  store.commit_scan_layer("A",1,"drug",4);std::filesystem::rename(directory,directory+".moved");
  EXPECT_FALSE(store.set_inventory_quantity("A",1,"drug",9).at("persisted").get<bool>());
  EXPECT_EQ(first().at("quantity"),9);std::filesystem::rename(directory+".moved",directory);
  {std::ifstream file(directory+"/sample.inventory.json");EXPECT_EQ(Json::parse(file).at("layers")[0].at("quantity"),4);}
  EXPECT_TRUE(store.set_inventory_quantity("A",1,"drug",9).at("persisted").get<bool>());
  {std::ifstream file(directory+"/sample.inventory.json");EXPECT_EQ(Json::parse(file).at("layers")[0].at("quantity"),9);}
}

TEST_F(InventoryTest, ActiveOwnerPreventsOfflineSnapshotAndOverwrite)
{
  store.set_inventory_quantity("A",1,"drug",4);
  InventoryStore offline;offline.load_inventory(path,warehouse);
  EXPECT_EQ(offline.error(),"inventory_owner_active");
  EXPECT_FALSE(offline.set_inventory_quantity("A",1,"drug",9).at("persisted").get<bool>());
  std::ifstream file(directory+"/sample.inventory.json");
  EXPECT_EQ(Json::parse(file).at("layers")[0].at("quantity"),4);
}
TEST_F(InventoryTest, StartupReadsOfflineEditAfterWriterReleasesLock)
{
  store.load_inventory("",{});  // Release the former runtime owner.
  {InventoryStore offline;offline.load_inventory(path,warehouse);
    ASSERT_TRUE(offline.set_inventory_quantity("A",1,"drug",6).at("persisted").get<bool>());}
  store.load_inventory(path,warehouse);
  EXPECT_TRUE(store.error().empty());EXPECT_EQ(store.effective_quantity(warehouse.targets[0]),6);
}
