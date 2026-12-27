#pragma once

#include <string>
#include <string_view>

namespace k1muse_perception
{
// Matching only: preserve raw OCR text separately. Fold full-width ASCII and
// remove ASCII/ideographic whitespace; no spelling correction or fuzzy match.
inline std::string normalize_ocr_text(std::string_view text)
{
  std::string result;
  result.reserve(text.size());
  for (size_t i = 0; i < text.size();) {
    const auto c = static_cast<unsigned char>(text[i]);
    if (i + 2 < text.size()) {
      const auto b = static_cast<unsigned char>(text[i + 1]);
      const auto d = static_cast<unsigned char>(text[i + 2]);
      if (c == 0xe3 && b == 0x80 && d == 0x80) {i += 3; continue;}
      if (c == 0xef && (b == 0xbc || b == 0xbd) && (d & 0xc0) == 0x80) {
        const unsigned code = ((c & 15u) << 12) | ((b & 63u) << 6) | (d & 63u);
        if (code >= 0xff01 && code <= 0xff5e) {
          result.push_back(static_cast<char>(code - 0xfee0)); i += 3; continue;
        }
      }
    }
    if (c != ' ' && !(c >= '\t' && c <= '\r')) {result.push_back(text[i]);}
    ++i;
  }
  return result;
}
}  // namespace k1muse_perception
