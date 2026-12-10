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

#include "HttpTemplateEngine.hpp"

#include <curl/curl.h>

#include <algorithm>
#include <cctype>
#include <utility>

#include <sndfile.hh>
#include "format.hpp"
#include <nlohmann/json.hpp>
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/config.hpp"
#include "curl_handles.hpp"
#include "http_request.hpp"

namespace audio2_stream
{

namespace
{

auto engine_logger = rclcpp::get_logger("audio2_stream.tts");

}  // namespace

// decode_sound_file

std::optional<std::string> decode_sound_file(
  const std::vector<uint8_t> & file, const TtsEngine::FormatCallback & on_format,
  const TtsEngine::AudioCallback & on_audio, const std::atomic<bool> & stop)
{
  VIO_SOUNDFILE_HANDLE vio_handle;
  if (auto error = ropen_vio_from_vector(file, vio_handle)) {
    return error;
  }
  SndfileHandle & sound = vio_handle.fileh;
  int channels = sound.channels();
  if (!on_format({sound.samplerate(), channels, TtsSampleFormat::F32})) {
    return std::nullopt;
  }
  constexpr int PIECE_FRAMES = 1024;
  std::vector<float> piece(static_cast<std::size_t>(PIECE_FRAMES) * channels);
  while (!stop.load()) {
    int samples = sfg_read(sound, SFG_FLOAT, piece.data(), PIECE_FRAMES * channels);
    if (samples <= 0) {
      break;
    }
    if (!on_audio(piece.data(), static_cast<std::size_t>(samples / channels))) {
      break;
    }
  }
  return std::nullopt;
}

// HttpTemplateEngine

namespace
{

// The message in a JSON error reply, or "" if it has none that is text
std::string json_error_message(const nlohmann::json & value)
{
  if (value.is_string()) {
    return value.get<std::string>();
  }
  if (!value.is_object()) {
    return "";
  }
  // {"error": ...} (ours, OpenAI's), {"detail": ...} (ElevenLabs', FastAPI's), {"message": ...}
  for (const char * key : {"error", "detail", "message"}) {
    if (value.contains(key)) {
      std::string message = json_error_message(value[key]);
      if (!message.empty()) {
        return message;
      }
    }
  }
  return "";
}

// Longest server message included in an error
constexpr std::size_t MAX_ERROR_MESSAGE = 300;

}  // namespace

std::string http_error_message(long http_code, const std::vector<uint8_t> & reply)
{
  std::string error = audio2_stream::format("HTTP error code: {}", http_code);
  std::string text(reply.begin(), reply.end());
  std::string message;
  try {
    message = json_error_message(nlohmann::json::parse(text));
  } catch (const nlohmann::json::exception &) {
    // Not JSON: use it as it is, if it is text
    if (std::none_of(text.begin(), text.end(), [](char c) {return c == '\0';})) {
      message = text;
    }
  }
  // One line, without control characters, and not too long
  for (char & c : message) {
    if (std::iscntrl(static_cast<unsigned char>(c))) {
      c = ' ';
    }
  }
  auto first = message.find_first_not_of(' ');
  message = first == std::string::npos ? "" : message.substr(first);
  message.erase(message.find_last_not_of(' ') + 1);
  if (message.size() > MAX_ERROR_MESSAGE) {
    message = message.substr(0, MAX_ERROR_MESSAGE) + "...";
  }
  return message.empty() ? error : error + ": " + message;
}

bool has_header(const std::vector<std::string> & headers, const std::string & name)
{
  auto lower = [](std::string text) {
      std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
          return static_cast<char>(std::tolower(c));
        });
      return text;
    };
  std::string prefix = lower(name) + ":";
  return std::any_of(headers.begin(), headers.end(), [&](const std::string & header) {
             return lower(header).rfind(prefix, 0) == 0;
           });
}

HttpTemplateEngine::HttpTemplateEngine(std::filesystem::path template_path, HttpLimits limits)
: template_path_(std::move(template_path)), limits_(limits)
{
  http::initialize_curl();
}

std::optional<std::string> HttpTemplateEngine::initialize(rclcpp::Node &, const std::string &)
{
  return std::nullopt;
}

std::optional<std::string> HttpTemplateEngine::synthesize(
  const TtsParams & params, const FormatCallback & on_format,
  const AudioCallback & on_audio, const std::atomic<bool> & stop)
{
  nlohmann::json vars;
  if (!params.model.empty()) {
    vars["model"] = http::json_string_contents(params.model);
  }
  if (!params.format.empty()) {
    vars["format"] = http::json_string_contents(params.format);
  }
  if (!params.voice.empty()) {
    vars["voice"] = http::json_string_contents(params.voice);
  }
  vars["text"] = http::json_string_contents(params.text);

  nlohmann::json request;
  if (auto error = http::render_template(template_path_, vars, request)) {
    return error;
  }
  if (!request["url"].is_string()) {
    return std::string("Template rendering failed: url is not a string");
  } else if (!request["headers"].is_array()) {
    return std::string("Template rendering failed: headers is not an array");
  } else if (!request["body"].is_object()) {
    return std::string("Template rendering failed: body is not an object");
  }
  for (const auto & header : request["headers"]) {
    if (!header.is_string()) {
      return std::string("Template rendering failed: a header is not a string");
    }
  }

  // Declared before the header list, so that it is freed before the handle is returned to the
  // pool
  const auto lease = curl_pool_.acquire();
  CURL * curl = lease.get();
  if (!curl) {
    return std::string("Failed to initialize CURL");
  }
  std::string url = request["url"].get<std::string>();
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  std::vector<std::string> header_lines;
  for (const auto & header : request["headers"]) {
    header_lines.push_back(header.get<std::string>());
  }
  // The body is JSON, unless the template says otherwise
  if (!has_header(header_lines, "Content-Type")) {
    header_lines.push_back("Content-Type: application/json");
  }
  http::CurlSlist header_list;
  for (const auto & header : header_lines) {
    http::append_header(header_list, header);
  }
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, header_list.get());
  std::string body = request["body"].dump();
  curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body.c_str());

  RCLCPP_INFO(engine_logger, "Sending text-to-speech request to %s", url.c_str());
  std::vector<uint8_t> reply;
  long http_code = 0;
  auto error = http::perform(curl, limits_, stop, reply, http_code);

  if (stop.load()) {
    return std::nullopt;
  }
  if (error) {
    return error;
  }
  if (http_code != 200) {
    return http_error_message(http_code, reply);
  }
  if (reply.empty()) {
    return std::string("No audio data received");
  }
  return decode_sound_file(reply, on_format, on_audio, stop);
}

}  // namespace audio2_stream
