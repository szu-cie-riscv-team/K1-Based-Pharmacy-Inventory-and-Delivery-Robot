#include <gtest/gtest.h>
#include "k1muse_manager/voice_intent.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>
#include <unistd.h>

using namespace k1muse_manager;
namespace
{
class IntentConfigTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * artifacts = std::getenv("K1MUSE_TEST_ARTIFACT_DIR");
    std::string name = std::string(artifacts ? artifacts : "/tmp") + "/intent-XXXXXX";
    ASSERT_NE(::mkdtemp(name.data()), nullptr);
    dir = name;
  }
  void TearDown() override {std::filesystem::remove_all(dir);}
  std::string dir;
  IntentJson fields()
  {
    auto value = CloudConfig{}.public_json(); value.erase("api_key_set");
    value["api_key"] = "test-key-not-a-real-credential"; return value;
  }
};

TEST(VoiceIntent, CloudPrescriptionKeepsBothIdentifiers)
{
  const auto text=R"({"prescription_claim":{"order_no":"0014","phone_tail":"0086"}})";
  const auto result=parse_voice_intent(text,true);
  EXPECT_EQ(result.action,"prescription_claim");
  EXPECT_EQ(result.claim.at("order_no"),"0014");
  EXPECT_EQ(result.claim.at("phone_tail"),"0086");
  EXPECT_THROW(parse_voice_intent(text),std::invalid_argument);
  for(const auto bad:{R"({"order_no":14,"phone_tail":"0086"})",R"({"order_no":"14"})",
    R"({"order_no":"","phone_tail":"0086"})",R"({"order_no":"14","phone_tail":"086"})",
    R"({"order_no":"14","phone_tail":"00A6"})"}) {
    EXPECT_THROW(parse_voice_intent(std::string("{\"prescription_claim\":")+bad+"}",true),std::invalid_argument);
  }
}

TEST(VoiceIntent, CompactListsKeepQuantitiesAndSeparateFormatFromDispatch)
{
  const auto intent = parse_voice_intent(R"({"fetch":[["酒精",2],["感冒灵颗粒",1]]})");
  ASSERT_EQ(intent.items.size(), 2u);
  EXPECT_EQ(intent.items[0].quantity, 2);
  EXPECT_EQ(intent.items[1].drug, "感冒灵颗粒");
  EXPECT_EQ(intent.items[1].quantity, 1);
  EXPECT_EQ(parse_voice_intent(R"({"fetch":[["青霉素",4]]})").items.at(0).quantity, 4);
  EXPECT_EQ(parse_voice_intent(R"({"survey":"酒精"})").drug, "酒精");
  EXPECT_EQ(parse_voice_intent(R"({"survey":""})").drug, "");
  EXPECT_EQ(parse_voice_intent(R"({"unknown":0})").action, "unknown");
  for (const auto * text : {
      R"({"fetch":[]})", R"({"fetch":[["酒精",true]]})",
      R"({"fetch":[["酒精",1.0]]})", R"({"fetch":[["酒精",0]]})",
      R"({"fetch":[["酒精",-1]]})", R"({"fetch":[["",1]]})",
      R"({"fetch":[["酒精",256]]})", R"({"fetch":[["酒精",18446744073709551615]]})",
      R"({"fetch":[["酒精",1]],"survey":""})", R"({"survey":"   "})",
      R"({"unknown":1})", R"({"unknown":0.0})", R"({"unknown":false})",
      R"({"action":"fetch","drug":"酒精","quantity":1})", "解释：{\"unknown\":0}"}) {
    EXPECT_THROW(parse_voice_intent(text), std::invalid_argument) << text;
  }
}

TEST(VoiceIntent, RestockIsAcceptedOnlyForTheCloudContract)
{
  EXPECT_EQ(parse_voice_intent(R"({"restock":1})",true).action,"restock");
  EXPECT_THROW(parse_voice_intent(R"({"restock":1})"),std::invalid_argument);
  EXPECT_THROW(parse_voice_intent(R"({"restock":0})",true),std::invalid_argument);
  EXPECT_THROW(parse_voice_intent(R"({"restock":1,"survey":""})",true),std::invalid_argument);
}

TEST_F(IntentConfigTest, LocalConfigAndSchema)
{
  std::ofstream(dir + "/local_llm.default.yaml") <<
    "local: {server_binary: /usr/bin/llama-server, model_path: /tmp/model.gguf, "
    "port: 8091, cpu_ids: [0, 1, 2, 3], threads: 4, context_size: 1024, "
    "batch_size: 128, ubatch_size: 128, mmap: false, flash_attention: auto, "
    "poll_level: 0, max_tokens: 96, startup_timeout_ms: 60000, request_timeout_ms: 10000}\n";
  std::ofstream(dir + "/local_prompt.default.yaml") << "system_prompt: 只输出JSON\n";
  VoiceLocalConfig config(dir + "/local_llm.yaml", dir + "/local_prompt.yaml");
  ASSERT_TRUE(config.error.empty()) << config.error;
  EXPECT_EQ(config.config.threads, 4);
  EXPECT_FALSE(std::filesystem::exists(dir + "/local_llm.yaml"));
  const auto schema = IntentJson::parse(voice_intent_schema());
  ASSERT_EQ(schema.at("anyOf").size(), 3u);
  const auto & fetch = schema.at("anyOf").at(0).at("properties").at("fetch");
  EXPECT_EQ(fetch.at("items").at("prefixItems").size(), 2u);
  EXPECT_FALSE(fetch.contains("maxItems"));
  EXPECT_EQ(schema.at("anyOf").at(2).at("properties").at("unknown").at("const"), 0);
}

TEST_F(IntentConfigTest, SavesReadsKeepsAndExplicitlyClearsKey)
{
  const auto api = dir + "/cloud_api.yaml", prompt = dir + "/cloud_prompt.yaml";
  VoiceCloudConfig store(api, prompt);
  store.save_api(fields()); store.save_prompt({{"system_prompt", "只输出三字段 JSON。"}});
  EXPECT_TRUE(store.ready());
  auto change = fields(); change.erase("api_key"); change["model"] = "another-model";
  store.save_api(change);
  VoiceCloudConfig read(api, prompt);
  EXPECT_EQ(read.api.model, "another-model");
  EXPECT_EQ(read.api.api_key, store.api.api_key);
  EXPECT_EQ(read.prompt, "只输出三字段 JSON。");
  EXPECT_FALSE(read.api.public_json().contains("api_key"));
  change["api_key"] = ""; read.save_api(change);
  EXPECT_FALSE(read.ready());
  EXPECT_FALSE(VoiceCloudConfig(api, prompt).api.public_json()["api_key_set"].get<bool>());
}

TEST_F(IntentConfigTest, FailedSavePreservesPreviousMemoryAndFile)
{
  VoiceCloudConfig store(dir + "/cloud_api.yaml", dir + "/cloud_prompt.yaml");
  store.save_api(fields());
  auto invalid = fields(); invalid["request_timeout_ms"] = 1;
  EXPECT_THROW(store.save_api(invalid), std::invalid_argument);
  EXPECT_EQ(VoiceCloudConfig(dir + "/cloud_api.yaml", "").api.model, store.api.model);
  std::filesystem::remove_all(dir);
  std::ofstream(dir) << "parent is a file";
  EXPECT_THROW(store.save_api(fields()), std::runtime_error);
  EXPECT_FALSE(store.api.api_key.empty());
}

TEST_F(IntentConfigTest, ReadsTemplatesWithoutCreatingAndRepairsFilesIndependently)
{
  std::ofstream(dir + "/cloud_api.default.yaml") <<
    "cloud: {api_type: deepseek, base_url: 'https://api.deepseek.com', model: deepseek-flash, "
    "api_key: '', connect_timeout_ms: 2000, request_timeout_ms: 8000, max_tokens: 256}";
  std::ofstream(dir + "/cloud_prompt.default.yaml") << "system_prompt: 初始提示词";
  VoiceCloudConfig store(dir + "/cloud_api.yaml", dir + "/cloud_prompt.yaml");
  EXPECT_TRUE(store.api_error.empty()); EXPECT_TRUE(store.prompt_error.empty());
  EXPECT_FALSE(std::filesystem::exists(dir+"/cloud_api.yaml"));
  EXPECT_FALSE(std::filesystem::exists(dir+"/cloud_prompt.yaml"));
  store.save_api(fields()); store.save_prompt({{"system_prompt", "现场提示词"}});
  std::ofstream(dir + "/cloud_prompt.yaml") << "[invalid";
  VoiceCloudConfig repair(dir + "/cloud_api.yaml", dir + "/cloud_prompt.yaml");
  EXPECT_EQ(repair.api.api_key, store.api.api_key);
  EXPECT_FALSE(repair.prompt_error.empty());
  repair.save_prompt({{"system_prompt", "修复提示词"}});
  EXPECT_TRUE(repair.ready());
}

TEST_F(IntentConfigTest, StartupModePersistsWithoutOverwritingAndBadFileIsRepairable)
{
  const auto path = dir + "/voice_intent.yaml";
  std::ofstream(dir + "/voice_intent.default.yaml") << "startup_mode: rules\n";
  VoiceStartupConfig mode(path); EXPECT_EQ(mode.mode, "rules"); EXPECT_TRUE(mode.error.empty());
  mode.save_mode("cloud"); EXPECT_EQ(VoiceStartupConfig(path).mode, "cloud");
  EXPECT_THROW(mode.save_mode("invalid"), std::invalid_argument);
  EXPECT_EQ(VoiceStartupConfig(path).mode, "cloud");
  std::ofstream(path) << "startup_mode: broken\n";
  VoiceStartupConfig broken(path); EXPECT_EQ(broken.mode, "rules"); EXPECT_FALSE(broken.error.empty());
  broken.save_mode("rules"); EXPECT_TRUE(VoiceStartupConfig(path).error.empty());
}

TEST(CloudRequest, UsesOnlyCurrentSentenceAndProviderSupportedOptions)
{
  CloudJob job; job.text = "帮我拿两盒酒精"; job.system_prompt = "输出 JSON";
  auto body = cloud_request_json(job);
  ASSERT_EQ(body["messages"].size(), 2U);
  EXPECT_EQ(body["messages"][1]["content"], job.text);
  EXPECT_EQ(body["thinking"]["type"], "disabled");
  EXPECT_EQ(body["response_format"]["type"], "json_object");
  EXPECT_FALSE(body["stream"].get<bool>());
  job.config.api_type = "openai_compatible";
  EXPECT_FALSE(cloud_request_json(job).contains("thinking"));
}

TEST(CloudWorker, HoldsAdmissionUntilResultConsumedAndSupportsCancellation)
{
  std::atomic_int calls{0};
  VoiceCloudWorker worker([&](const CloudJob &, const std::atomic_bool & cancel) {
      ++calls;
      for (int n = 0; n < 10 && !cancel.load(); ++n) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      return CloudReply{200, "{}", cancel.load() ? "canceled" : ""};
    });
  ASSERT_TRUE(worker.start({}));
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  EXPECT_TRUE(worker.busy()); EXPECT_FALSE(worker.start({}));
  ASSERT_TRUE(worker.take_result().has_value());
  EXPECT_FALSE(worker.busy());
  ASSERT_TRUE(worker.start({})); worker.cancel(true);
  std::optional<CloudResult> result;
  for (int n = 0; n < 100 && !result; ++n) {
    result = worker.take_result(); std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_TRUE(result); EXPECT_EQ(result->reply.error, "canceled");
  EXPECT_GE(calls.load(), 1); EXPECT_LE(calls.load(), 2);
}
}  // namespace
