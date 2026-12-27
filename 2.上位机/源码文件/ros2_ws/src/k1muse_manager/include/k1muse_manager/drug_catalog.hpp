#pragma once

#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

namespace k1muse_manager
{
struct VoiceDrug
{
  std::string name;
  std::vector<std::string> aliases;
  std::optional<std::vector<std::string>> ocr_keywords{};
  std::string ocr_error{};
};

std::vector<VoiceDrug> parse_drug_catalog(const nlohmann::json & document);
std::vector<VoiceDrug> load_drug_catalog(const std::string & path);
nlohmann::json drug_catalog_json(const std::vector<VoiceDrug> & drugs, bool include_ocr = true);
}  // namespace k1muse_manager
