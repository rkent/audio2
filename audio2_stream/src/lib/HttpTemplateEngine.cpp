#include "HttpTemplateEngine.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include "format.hpp"
#include <mutex>
#include <utility>

#include <curl/curl.h>
#include <inja/inja.hpp>
#include <nlohmann/json.hpp>
#include <sndfile.hh>

#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/config.hpp"

namespace audio2_stream
{

namespace
{

auto engine_logger = rclcpp::get_logger("audio2_stream/tts");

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

// A string escaped for use between the quotes of a JSON string literal. Invalid UTF-8 is
// replaced rather than throwing.
std::string json_string_contents(const std::string & value)
{
  std::string quoted = nlohmann::json(value).dump(-1, ' ', false,
      nlohmann::json::error_handler_t::replace);
  return quoted.substr(1, quoted.size() - 2);
}

// The reply as it arrives, up to a limit
struct Reply
{
  std::vector<uint8_t> data;
  std::size_t max_bytes = 0;
  bool too_large = false;
};

size_t write_callback(void * contents, size_t size, size_t nmemb, void * userp)
{
  size_t bytes = size * nmemb;
  auto * reply = static_cast<Reply *>(userp);
  if (reply->data.size() + bytes > reply->max_bytes) {
    reply->too_large = true;
    return 0;  // Aborts the transfer
  }
  auto * data = static_cast<uint8_t *>(contents);
  reply->data.insert(reply->data.end(), data, data + bytes);
  return bytes;
}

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

// Called by curl during the transfer; a nonzero return aborts it
int progress_callback(void * userp, curl_off_t, curl_off_t, curl_off_t, curl_off_t)
{
  return static_cast<const std::atomic<bool> *>(userp)->load() ? 1 : 0;
}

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
  // Done once, before any request: curl_easy_init() would otherwise do it on the first request,
  // which before curl 7.84 is not safe when two requests start at once
  static std::once_flag curl_initialized;
  std::call_once(curl_initialized, [] {curl_global_init(CURL_GLOBAL_DEFAULT);});
}

std::optional<std::string> HttpTemplateEngine::initialize(rclcpp::Node &, const std::string &)
{
  return std::nullopt;
}

std::optional<std::string> HttpTemplateEngine::synthesize(
  const TtsParams & params, const FormatCallback & on_format,
  const AudioCallback & on_audio, const std::atomic<bool> & stop)
{
  inja::Environment env;
  env.add_callback("env", 1, [](inja::Arguments & args) {
      std::string name = args.at(0)->get<std::string>();
      const char * value = std::getenv(name.c_str());
      return std::string(value ? value : "");
    });

  // Templates place the values inside JSON string literals ("{{ text }}"), so escape them as
  // JSON string contents. Otherwise a quote, backslash or newline in the request makes the
  // rendered JSON invalid, or injects other fields into it.
  nlohmann::json vars;
  if (!params.model.empty()) {
    vars["model"] = json_string_contents(params.model);
  }
  if (!params.format.empty()) {
    vars["format"] = json_string_contents(params.format);
  }
  if (!params.voice.empty()) {
    vars["voice"] = json_string_contents(params.voice);
  }
  vars["text"] = json_string_contents(params.text);

  nlohmann::json request;
  try {
    inja::Template parsed = env.parse_template(template_path_.string());
    request = nlohmann::json::parse(env.render(parsed, vars));
  } catch (const std::exception & e) {
    return std::string("Template rendering failed: ") + e.what();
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

  CURL * curl = curl_easy_init();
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
  struct curl_slist * headers = nullptr;
  for (const auto & header : header_lines) {
    headers = curl_slist_append(headers, header.c_str());
  }
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
  std::string body = request["body"].dump();
  curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body.c_str());
  curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 1L);
  curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 2L);
  Reply reply;
  reply.max_bytes = limits_.max_reply_bytes;
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, static_cast<void *>(&reply));
  // A server that does not answer, or stops sending, is an error rather than a request that
  // waits until the stream is stopped
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, limits_.connect_timeout_s);
  curl_easy_setopt(curl, CURLOPT_LOW_SPEED_LIMIT, 1L);
  curl_easy_setopt(curl, CURLOPT_LOW_SPEED_TIME, limits_.stall_timeout_s);
  // Checked during the transfer (about once a second while waiting), so a stopped stream does
  // not wait for a slow server
  curl_easy_setopt(curl, CURLOPT_XFERINFOFUNCTION, progress_callback);
  curl_easy_setopt(curl, CURLOPT_XFERINFODATA, const_cast<std::atomic<bool> *>(&stop));
  curl_easy_setopt(curl, CURLOPT_NOPROGRESS, 0L);
  // Avoid signals, which are unsafe with several threads
  curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);

  RCLCPP_INFO(engine_logger, "Sending text-to-speech request to %s", url.c_str());
  CURLcode res = curl_easy_perform(curl);
  long http_code = 0;
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);
  curl_slist_free_all(headers);
  curl_easy_cleanup(curl);

  if (stop.load()) {
    return std::nullopt;
  }
  if (reply.too_large) {
    return audio2_stream::format(
      "The reply is larger than the limit of {} bytes", limits_.max_reply_bytes);
  }
  if (res == CURLE_OPERATION_TIMEDOUT) {
    return audio2_stream::format(
      "CURL error: {} (no connection within {} s, or no data for {} s)", curl_easy_strerror(res),
      limits_.connect_timeout_s, limits_.stall_timeout_s);
  }
  if (res != CURLE_OK) {
    return std::string("CURL error: ") + curl_easy_strerror(res);
  }
  if (http_code != 200) {
    return http_error_message(http_code, reply.data);
  }
  if (reply.data.empty()) {
    return std::string("No audio data received");
  }
  return decode_sound_file(reply.data, on_format, on_audio, stop);
}

}  // namespace audio2_stream
