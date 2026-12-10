// Copyright (c) 2026 R. Kent James <kent@caspia.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "whisper_languages.hpp"

#include <algorithm>
#include <cctype>
#include <map>
#include <set>

namespace audio2_stream
{

namespace
{

// Whisper's languages (whisper/tokenizer.py's LANGUAGES), and its other names for them
// (TO_LANGUAGE_CODE): name to code
const std::map<std::string, std::string> & language_codes()
{
  static const std::map<std::string, std::string> codes = {
    {"english", "en"}, {"chinese", "zh"}, {"german", "de"}, {"spanish", "es"},
    {"russian", "ru"}, {"korean", "ko"}, {"french", "fr"}, {"japanese", "ja"},
    {"portuguese", "pt"}, {"turkish", "tr"}, {"polish", "pl"}, {"catalan", "ca"},
    {"dutch", "nl"}, {"arabic", "ar"}, {"swedish", "sv"}, {"italian", "it"},
    {"indonesian", "id"}, {"hindi", "hi"}, {"finnish", "fi"}, {"vietnamese", "vi"},
    {"hebrew", "he"}, {"ukrainian", "uk"}, {"greek", "el"}, {"malay", "ms"},
    {"czech", "cs"}, {"romanian", "ro"}, {"danish", "da"}, {"hungarian", "hu"},
    {"tamil", "ta"}, {"norwegian", "no"}, {"thai", "th"}, {"urdu", "ur"},
    {"croatian", "hr"}, {"bulgarian", "bg"}, {"lithuanian", "lt"}, {"latin", "la"},
    {"maori", "mi"}, {"malayalam", "ml"}, {"welsh", "cy"}, {"slovak", "sk"},
    {"telugu", "te"}, {"persian", "fa"}, {"latvian", "lv"}, {"bengali", "bn"},
    {"serbian", "sr"}, {"azerbaijani", "az"}, {"slovenian", "sl"}, {"kannada", "kn"},
    {"estonian", "et"}, {"macedonian", "mk"}, {"breton", "br"}, {"basque", "eu"},
    {"icelandic", "is"}, {"armenian", "hy"}, {"nepali", "ne"}, {"mongolian", "mn"},
    {"bosnian", "bs"}, {"kazakh", "kk"}, {"albanian", "sq"}, {"swahili", "sw"},
    {"galician", "gl"}, {"marathi", "mr"}, {"punjabi", "pa"}, {"sinhala", "si"},
    {"khmer", "km"}, {"shona", "sn"}, {"yoruba", "yo"}, {"somali", "so"},
    {"afrikaans", "af"}, {"occitan", "oc"}, {"georgian", "ka"}, {"belarusian", "be"},
    {"tajik", "tg"}, {"sindhi", "sd"}, {"gujarati", "gu"}, {"amharic", "am"},
    {"yiddish", "yi"}, {"lao", "lo"}, {"uzbek", "uz"}, {"faroese", "fo"},
    {"haitian creole", "ht"}, {"pashto", "ps"}, {"turkmen", "tk"}, {"nynorsk", "nn"},
    {"maltese", "mt"}, {"sanskrit", "sa"}, {"luxembourgish", "lb"}, {"myanmar", "my"},
    {"tibetan", "bo"}, {"tagalog", "tl"}, {"malagasy", "mg"}, {"assamese", "as"},
    {"tatar", "tt"}, {"hawaiian", "haw"}, {"lingala", "ln"}, {"hausa", "ha"},
    {"bashkir", "ba"}, {"javanese", "jw"}, {"sundanese", "su"}, {"cantonese", "yue"},
    // Other names
    {"burmese", "my"}, {"valencian", "ca"}, {"flemish", "nl"}, {"haitian", "ht"},
    {"letzeburgesch", "lb"}, {"pushto", "ps"}, {"panjabi", "pa"}, {"moldavian", "ro"},
    {"moldovan", "ro"}, {"sinhalese", "si"}, {"castilian", "es"}, {"mandarin", "zh"},
  };
  return codes;
}

const std::set<std::string> & known_codes()
{
  static const std::set<std::string> codes = [] {
      std::set<std::string> all;
      for (const auto & [name, code] : language_codes()) {
        all.insert(code);
      }
      return all;
    }();
  return codes;
}

}  // namespace

std::string language_code(const std::string & name)
{
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  if (known_codes().contains(lower)) {
    return lower;
  }
  const auto found = language_codes().find(lower);
  return found == language_codes().end() ? name : found->second;
}

}  // namespace audio2_stream
