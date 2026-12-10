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

#ifndef LIB__HTTPTEMPLATEENGINE_HPP_
#define LIB__HTTPTEMPLATEENGINE_HPP_

// Internal to the audio2_stream library; not installed.
//
// The text-to-speech engine of the HTTP template providers (templates/tts/*.json). Other
// providers are workers (such as espeak, in the audio2_espeak_tts package) or plugins.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/TtsEngine.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "curl_handles.hpp"

namespace audio2_stream
{

// Limits on a request to a speech server
struct HttpLimits
{
  // Seconds to wait for the connection to be made
  long connect_timeout_s = 10;
  // Seconds the transfer may go on at less than 1 byte a second before it is abandoned. This
  // includes waiting for the reply, while the server synthesizes, so it must allow for the
  // longest text a server takes to speak.
  long stall_timeout_s = 120;
  // Largest reply accepted (100 MB: about 10 minutes of 44.1 kHz stereo 32-bit audio)
  std::size_t max_reply_bytes = 100 * 1024 * 1024;
};

// A request to a speech server described by a JSON template (templates/tts/<name>.json): the
// URL, headers and body, rendered with inja from the request's text, voice, model and format.
// The template is read for each request, so edits take effect at once. The reply is a sound
// file in any format libsndfile reads.
class AUDIO2_STREAM_PUBLIC HttpTemplateEngine : public TtsEngine
{
public:
  explicit HttpTemplateEngine(std::filesystem::path template_path, HttpLimits limits = {});

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::optional<std::string> synthesize(
    const TtsParams & params, const FormatCallback & on_format,
    const AudioCallback & on_audio, const std::atomic<bool> & stop) override;
  // Requests made at once each use their own handle from curl_pool_
  bool thread_safe() const override {return true;}

private:
  std::filesystem::path template_path_;
  HttpLimits limits_;
  // Handles kept between requests, with their connections
  http::CurlPool curl_pool_;
};

// The error for a reply with a status other than 200: the status, and the server's message
// from the reply body if it has one (as {"error": "..."}, {"error": {"message": "..."}},
// {"detail": ...} or {"message": "..."}, or plain text)
AUDIO2_STREAM_PUBLIC
std::string http_error_message(long http_code, const std::vector<uint8_t> & reply);

// Whether headers ("Name: value" lines) include one named name, in any case
AUDIO2_STREAM_PUBLIC
bool has_header(const std::vector<std::string> & headers, const std::string & name);

// Pass a sound file held in memory to on_format and on_audio, as 32-bit float
AUDIO2_STREAM_PUBLIC
std::optional<std::string> decode_sound_file(
  const std::vector<uint8_t> & file, const TtsEngine::FormatCallback & on_format,
  const TtsEngine::AudioCallback & on_audio, const std::atomic<bool> & stop);

}  // namespace audio2_stream

#endif  // LIB__HTTPTEMPLATEENGINE_HPP_
