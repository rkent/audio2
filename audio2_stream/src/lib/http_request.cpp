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

#include "http_request.hpp"

#include <curl/curl.h>

#include <cstdlib>
#include <exception>
#include <mutex>

#include <inja/inja.hpp>
#include "format.hpp"

namespace audio2_stream::http
{

namespace
{

// The reply as it arrives, up to a limit
struct Reply
{
  std::vector<uint8_t> * data = nullptr;
  std::size_t max_bytes = 0;
  bool too_large = false;
};

size_t write_callback(void * contents, size_t size, size_t nmemb, void * userp)
{
  size_t bytes = size * nmemb;
  auto * reply = static_cast<Reply *>(userp);
  if (reply->data->size() + bytes > reply->max_bytes) {
    reply->too_large = true;
    return 0;  // Aborts the transfer
  }
  auto * data = static_cast<uint8_t *>(contents);
  reply->data->insert(reply->data->end(), data, data + bytes);
  return bytes;
}

// Called by curl during the transfer; a nonzero return aborts it
int progress_callback(void * userp, curl_off_t, curl_off_t, curl_off_t, curl_off_t)
{
  return static_cast<const std::atomic<bool> *>(userp)->load() ? 1 : 0;
}

}  // namespace

void initialize_curl()
{
  static std::once_flag curl_initialized;
  std::call_once(curl_initialized, [] {curl_global_init(CURL_GLOBAL_DEFAULT);});
}

std::string json_string_contents(const std::string & value)
{
  std::string quoted = nlohmann::json(value).dump(-1, ' ', false,
      nlohmann::json::error_handler_t::replace);
  return quoted.substr(1, quoted.size() - 2);
}

std::optional<std::string> render_template(
  const std::filesystem::path & path, const nlohmann::json & vars, nlohmann::json & request)
{
  inja::Environment env;
  env.add_callback("env", 1, [](inja::Arguments & args) {
      std::string name = args.at(0)->get<std::string>();
      const char * value = std::getenv(name.c_str());
      return std::string(value ? value : "");
    });
  try {
    inja::Template parsed = env.parse_template(path.string());
    request = nlohmann::json::parse(env.render(parsed, vars));
  } catch (const std::exception & e) {
    return std::string("Template rendering failed: ") + e.what();
  }
  return std::nullopt;
}

std::optional<std::string> perform(
  void * handle, const HttpLimits & limits, const std::atomic<bool> & stop,
  std::vector<uint8_t> & reply, long & http_code)
{
  CURL * curl = handle;
  curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 1L);
  curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 2L);
  Reply collected;
  collected.data = &reply;
  collected.max_bytes = limits.max_reply_bytes;
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, static_cast<void *>(&collected));
  // A server that does not answer, or stops sending, is an error rather than a request that
  // waits until the stream is stopped
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, limits.connect_timeout_s);
  curl_easy_setopt(curl, CURLOPT_LOW_SPEED_LIMIT, 1L);
  curl_easy_setopt(curl, CURLOPT_LOW_SPEED_TIME, limits.stall_timeout_s);
  // Checked during the transfer (about once a second while waiting), so a stopped stream does
  // not wait for a slow server
  curl_easy_setopt(curl, CURLOPT_XFERINFOFUNCTION, progress_callback);
  curl_easy_setopt(curl, CURLOPT_XFERINFODATA, const_cast<std::atomic<bool> *>(&stop));
  curl_easy_setopt(curl, CURLOPT_NOPROGRESS, 0L);
  // Avoid signals, which are unsafe with several threads
  curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);

  CURLcode res = curl_easy_perform(curl);
  http_code = 0;
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

  if (collected.too_large) {
    return audio2_stream::format(
      "The reply is larger than the limit of {} bytes", limits.max_reply_bytes);
  }
  if (res == CURLE_OPERATION_TIMEDOUT) {
    return audio2_stream::format(
      "CURL error: {} (no connection within {} s, or no data for {} s)", curl_easy_strerror(res),
      limits.connect_timeout_s, limits.stall_timeout_s);
  }
  if (res != CURLE_OK) {
    return std::string("CURL error: ") + curl_easy_strerror(res);
  }
  return std::nullopt;
}

}  // namespace audio2_stream::http
