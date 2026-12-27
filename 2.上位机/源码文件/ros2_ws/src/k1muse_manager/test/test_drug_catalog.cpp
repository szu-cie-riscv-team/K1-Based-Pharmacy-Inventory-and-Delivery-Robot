#include "k1muse_manager/drug_catalog.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <unistd.h>

using Json=nlohmann::json;
using namespace k1muse_manager;

TEST(DrugCatalog, SharedDocumentsRejectAmbiguityAndPreserveExplicitAliases)
{
  std::ifstream file(K1MUSE_CATALOG_FIXTURE);Json cases;file>>cases;
  for(const auto & value:cases.at("valid")) {
    EXPECT_EQ(drug_catalog_json(parse_drug_catalog(value.at("input"))),value.at("drugs"));
  }
  for(const auto & value:cases.at("invalid")) {
    EXPECT_THROW(parse_drug_catalog(value),std::exception)<<value;
  }
}

TEST(DrugCatalog, YamlMatchesJsonAndDoesNotRewriteOrHideBrokenFiles)
{
  const auto * artifacts=std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
  std::string dir=std::string(artifacts?artifacts:"/tmp")+"/catalog-XXXXXX";
  ASSERT_NE(mkdtemp(dir.data()),nullptr);
  const auto path=dir+"/drug_catalog.yaml";
  std::ifstream file(K1MUSE_CATALOG_FIXTURE);Json cases;file>>cases;
  for(const auto & value:cases.at("valid")) {
    std::ofstream(path)<<value.at("input").dump();
    EXPECT_EQ(drug_catalog_json(load_drug_catalog(path)),value.at("drugs"));
  }
  for(const auto & value:cases.at("invalid")) {
    std::ofstream(path)<<value.dump();
    EXPECT_THROW(load_drug_catalog(path),std::exception)<<value;
  }
  const std::string duplicate="drugs: []\ndrugs: []\n";
  std::ofstream(path)<<duplicate;
  EXPECT_THROW(load_drug_catalog(path),std::exception);
  std::ifstream unchanged(path);std::string raw((std::istreambuf_iterator<char>(unchanged)),{});
  EXPECT_EQ(raw,duplicate);
  std::filesystem::remove_all(dir);
}
