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

#ifndef LIB__HTTP_REQUEST_HPP_
#define LIB__HTTP_REQUEST_HPP_

// Internal to the audio2_stream library; not installed. Requests from templates, shared by the
// HTTP template engines of text-to-speech (HttpTemplateEngine) and speech-to-text
// (HttpSttEngine).

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "HttpTemplateEngine.hpp"

namespace audio2_stream::http
{

// Call curl_global_init(), once, before any request. curl_easy_init() would otherwise do it on
// the first request, which before curl 7.84 is not safe when two requests start at once.
void initialize_curl();

// A string escaped for use between the quotes of a JSON string literal. Invalid UTF-8 is
// replaced rather than throwing. Values given to templates are escaped so: templates place
// them inside JSON strings ("{{ text }}"), and a quote, backslash or newline would otherwise
// make the rendered JSON invalid, or inject other fields into it.
std::string json_string_contents(const std::string & value);

// Render the template at path with vars, with inja, and parse the result as JSON. Templates can
// call env("NAME") for an environment variable ("" if it is not set). Returns an error message
// on failure.
std::optional<std::string> render_template(
  const std::filesystem::path & path, const nlohmann::json & vars, nlohmann::json & request);

// Perform the request set up on curl (a CURL *), within limits, stopping early if stop is set.
// The reply's body goes into reply, and its status into http_code. Returns an error message if
// the transfer failed, but not for an HTTP error status, nor when stopped (check stop first).
std::optional<std::string> perform(
  void * curl, const HttpLimits & limits, const std::atomic<bool> & stop,
  std::vector<uint8_t> & reply, long & http_code);

}  // namespace audio2_stream::http

#endif  // LIB__HTTP_REQUEST_HPP_
