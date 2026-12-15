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

#include "HttpSttEngine.hpp"

#include <curl/curl.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <mutex>
#include <utility>

#include <nlohmann/json.hpp>
#include "EnergyVoiceDetector.hpp"
#include "format.hpp"
#include "http_request.hpp"
#include "pluginlib/class_loader.hpp"
#include "whisper_languages.hpp"

namespace audio2_stream
{

namespace
{

const rclcpp::Logger & engine_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.stt.http");
  return logger;
}

// The detector used, if installed, when the vad parameter is empty
constexpr const char * PREFERRED_DETECTOR = "silero";

void put16(std::vector<uint8_t> & out, uint16_t value)
{
  out.push_back(static_cast<uint8_t>(value & 0xff));
  out.push_back(static_cast<uint8_t>(value >> 8));
}

void put32(std::vector<uint8_t> & out, uint32_t value)
{
  for (int i = 0; i < 4; ++i) {
    out.push_back(static_cast<uint8_t>((value >> (8 * i)) & 0xff));
  }
}

void put_id(std::vector<uint8_t> & out, const char * id)
{
  out.insert(out.end(), id, id + 4);
}

// A form field's value from the rendered template: a string, or a number or boolean as JSON
// text. nullopt for a field that is left out (null).
std::optional<std::string> field_value(const nlohmann::json & value, std::string & error)
{
  if (value.is_string()) {
    return value.get<std::string>();
  }
  if (value.is_number() || value.is_boolean()) {
    return value.dump();
  }
  if (!value.is_null()) {
    error = "is not a string, number or boolean";
  }
  return std::nullopt;
}

std::string trim(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
}

// Whisper's notes for sounds that are not speech: "[BLANK_AUDIO]", "(wind blowing)"
bool is_sound_note(const std::string & text)
{
  return text.size() >= 2 &&
         ((text.front() == '[' && text.back() == ']') ||
         (text.front() == '(' && text.back() == ')') ||
         (text.front() == '*' && text.back() == '*'));
}

// The value at pointer in json, or nullptr if there is none. Sets error if pointer is not a
// JSON pointer.
const nlohmann::json * at_pointer(
  const nlohmann::json & json, const std::string & pointer, std::string & error)
{
  nlohmann::json::json_pointer parsed;
  try {
    parsed = nlohmann::json::json_pointer(pointer);
  } catch (const nlohmann::json::exception &) {
    error = "The template's " + pointer + " is not a JSON pointer";
    return nullptr;
  }
  if (!json.contains(parsed)) {
    return nullptr;
  }
  return &json.at(parsed);
}

}  // namespace

std::vector<uint8_t> encode_wav16(const float * samples, std::size_t count, int samplerate)
{
  const auto data_bytes = static_cast<uint32_t>(count * 2);
  std::vector<uint8_t> wav;
  wav.reserve(44 + data_bytes);
  put_id(wav, "RIFF");
  put32(wav, 36 + data_bytes);
  put_id(wav, "WAVE");
  put_id(wav, "fmt ");
  put32(wav, 16);
  put16(wav, 1);  // PCM
  put16(wav, 1);  // Mono
  put32(wav, static_cast<uint32_t>(samplerate));
  put32(wav, static_cast<uint32_t>(samplerate) * 2);
  put16(wav, 2);
  put16(wav, 16);
  put_id(wav, "data");
  put32(wav, data_bytes);
  for (std::size_t i = 0; i < count; ++i) {
    const float clamped = std::clamp(samples[i], -1.0f, 1.0f);
    const auto value = static_cast<int16_t>(std::lround(clamped * 32767.0f));
    put16(wav, static_cast<uint16_t>(value));
  }
  return wav;
}

std::optional<std::string> parse_transcription(
  const std::vector<uint8_t> & reply, const ReplyFormat & format, float no_speech_threshold,
  Transcription & result)
{
  result = Transcription{};
  const std::string body(reply.begin(), reply.end());
  const auto json = nlohmann::json::parse(body, nullptr, false);
  if (json.is_discarded()) {
    if (std::find(body.begin(), body.end(), '\0') != body.end()) {
      return std::string("The reply is neither JSON nor text");
    }
    result.text = trim(body);
    if (is_sound_note(result.text)) {
      result.text.clear();
    }
    return std::nullopt;
  }

  std::string error;
  const nlohmann::json * segments = nullptr;
  if (!format.segments.empty()) {
    segments = at_pointer(json, format.segments, error);
    if (!error.empty()) {
      return error;
    }
  }
  if (segments && segments->is_array() && !segments->empty()) {
    double probability_sum = 0.0;
    int probabilities = 0;
    for (const auto & segment : *segments) {
      if (!segment.is_object()) {
        continue;
      }
      const auto no_speech = segment.find("no_speech_prob");
      if (no_speech != segment.end() && no_speech->is_number() &&
        no_speech->get<double>() > no_speech_threshold)
      {
        continue;
      }
      const auto text = segment.find("text");
      if (text == segment.end() || !text->is_string()) {
        continue;
      }
      const std::string piece = trim(text->get<std::string>());
      if (piece.empty() || is_sound_note(piece)) {
        continue;
      }
      result.text += (result.text.empty() ? "" : " ") + piece;
      const auto logprob = segment.find("avg_logprob");
      if (logprob != segment.end() && logprob->is_number()) {
        probability_sum += std::exp(std::min(logprob->get<double>(), 0.0));
        ++probabilities;
      }
    }
    if (probabilities > 0) {
      result.confidence = static_cast<float>(probability_sum / probabilities);
    }
  } else {
    const nlohmann::json * text = at_pointer(json, format.text, error);
    if (!error.empty()) {
      return error;
    }
    if (!text || !text->is_string()) {
      return "The reply has no text at " + format.text + ": " + body.substr(0, 300);
    }
    result.text = trim(text->get<std::string>());
    if (is_sound_note(result.text)) {
      result.text.clear();
    }
  }

  if (!format.language.empty()) {
    const nlohmann::json * language = at_pointer(json, format.language, error);
    if (!error.empty()) {
      return error;
    }
    if (language && language->is_string()) {
      result.language = language_code(language->get<std::string>());
    }
  }
  return std::nullopt;
}

// One stream: the detector finds the utterances, and each is sent when it ends
class HttpSttEngine::Session : public SttSession
{
public:
  Session(
    const HttpSttEngine & engine, std::unique_ptr<VoiceDetectorSession> detector,
    SttParams params, ResultCallback on_result, const std::atomic<bool> & stop)
  : engine_(engine),
    detector_(std::move(detector)),
    params_(std::move(params)),
    on_result_(std::move(on_result)),
    stop_(stop),
    window_(engine.settings_.segmenter.window),
    segmenter_(engine.settings_.segmenter)
  {
  }

  std::optional<std::string> feed(const float * samples, std::size_t frames) override
  {
    audio_.insert(audio_.end(), samples, samples + frames);
    return process(false);
  }

  std::optional<std::string> finish() override
  {
    if (auto error = process(true)) {
      return error;
    }
    std::vector<SpeechSegment> segments;
    segmenter_.finish(segments);
    send_all(segments);
    return std::nullopt;
  }

private:
  // Run the detector once this many windows are waiting
  static constexpr int64_t BATCH_WINDOWS = 8;
  // Discard audio no longer needed once this much has built up
  static constexpr int64_t TRIM = SAMPLERATE;

  // Run the detector over the audio it has not seen, and send the speech that ends. At the end
  // of the stream, a last partial window is padded with silence.
  std::optional<std::string> process(bool at_end)
  {
    const int64_t end = base_ + static_cast<int64_t>(audio_.size());
    int64_t waiting = end - segmenter_.position();
    if (!at_end && waiting < BATCH_WINDOWS * window_) {
      return std::nullopt;
    }
    if (at_end && waiting % window_ != 0) {
      audio_.resize(audio_.size() + static_cast<std::size_t>(window_ - waiting % window_), 0.0f);
      waiting += window_ - waiting % window_;
    }
    const int64_t windows = waiting / window_;
    if (windows == 0) {
      return std::nullopt;
    }
    probabilities_.clear();
    const float * start = audio_.data() + (segmenter_.position() - base_);
    if (auto error = detector_->detect(start, static_cast<std::size_t>(windows * window_),
      probabilities_))
    {
      return "voice activity detection failed: " + *error;
    }
    if (static_cast<int64_t>(probabilities_.size()) != windows) {
      return std::string("voice activity detection gave an unexpected number of results");
    }
    std::vector<SpeechSegment> segments;
    for (float probability : probabilities_) {
      segmenter_.push(probability, segments);
    }
    send_all(segments);

    const int64_t keep = segmenter_.keep_from();
    if (keep - base_ >= TRIM) {
      audio_.erase(audio_.begin(), audio_.begin() + (keep - base_));
      base_ = keep;
    }
    return std::nullopt;
  }

  void send_all(std::vector<SpeechSegment> & segments)
  {
    drop_superseded_partials(segments);
    for (const auto & segment : segments) {
      if (stop_) {
        return;
      }
      send(segment);
    }
  }

  // A failed request loses its speech, but not the stream: the next may succeed
  void send(const SpeechSegment & segment)
  {
    const auto from = static_cast<std::size_t>(segment.start - base_);
    const auto count = static_cast<std::size_t>(segment.end - segment.start);
    Transcription heard;
    if (auto error = engine_.transcribe(audio_.data() + from, count, params_, stop_, heard)) {
      RCLCPP_ERROR(engine_logger(), "Speech-to-text provider %s: %s",
        engine_.name_.c_str(), error->c_str());
      return;
    }
    if (heard.text.empty()) {
      return;
    }
    SttTranscript transcript;
    transcript.text = heard.text;
    transcript.is_final = !segment.partial;
    transcript.start_seconds = static_cast<double>(segment.start) / SAMPLERATE;
    transcript.end_seconds = static_cast<double>(segment.end) / SAMPLERATE;
    transcript.language = heard.language.empty() ? params_.language : heard.language;
    transcript.confidence = heard.confidence;
    on_result_(transcript);
  }

  const HttpSttEngine & engine_;
  std::unique_ptr<VoiceDetectorSession> detector_;
  SttParams params_;
  ResultCallback on_result_;
  const std::atomic<bool> & stop_;
  const int64_t window_;
  SpeechSegmenter segmenter_;
  std::vector<float> probabilities_;
  // Audio from sample base_ of the stream on
  std::vector<float> audio_;
  int64_t base_ = 0;
};

HttpSttEngine::HttpSttEngine(std::filesystem::path template_path)
: template_path_(std::move(template_path)),
  name_(template_path_.stem().string())
{
  http::initialize_curl();
}

HttpSttEngine::~HttpSttEngine()
{
  // The detector before the loader of its plugin
  detector_.reset();
  loader_.reset();
}

std::optional<std::string> HttpSttEngine::initialize(rclcpp::Node & node, const std::string & name)
{
  name_ = name;
  auto declare = [&](const std::string & parameter, const auto & value, const char * description,
    const char * constraints) {
      const std::string full = name + "." + parameter;
      if (!node.has_parameter(full)) {
        rcl_interfaces::msg::ParameterDescriptor desc;
        desc.description = description;
        desc.additional_constraints = constraints;
        desc.read_only = true;
        node.declare_parameter(full, value, desc);
      }
      return node.get_parameter(full);
    };

  const std::string vad = declare("vad", std::string(),
      "Voice activity detector that finds the speech to send",
      "energy (built in), silero (from audio2_whisper_stt), or empty for silero if it is "
      "installed, else energy.").as_string();
  const double vad_threshold = declare("vad_threshold", 0.5,
      "Probability of speech above which audio is speech", "From 0 to 1.").as_double();
  const int64_t min_silence_ms = declare("min_silence_ms", int64_t{500},
      "Silence that ends a piece of speech, in milliseconds",
      "Each piece of speech is sent when it ends.").as_int();
  const int64_t min_speech_ms = declare("min_speech_ms", int64_t{250},
      "Shortest speech sent, in milliseconds", "").as_int();
  const int64_t speech_pad_ms = declare("speech_pad_ms", int64_t{200},
      "Audio included before and after speech, in milliseconds", "").as_int();
  const double max_segment_s = declare("max_segment_s", 25.0,
      "Longest speech sent at once, in seconds",
      "Longer speech is sent in pieces. From 1 to 600.").as_double();
  const double partial_interval_s = declare("partial_interval_s", 0.0,
      "How often to send speech still going on, for a partial result, in seconds",
      "0 for only final results. Each partial result sends all the speech so far.").as_double();
  const double no_speech_threshold = declare("no_speech_threshold", 0.6,
      "Segments of a reply the server thinks are not speech, with more than this probability, "
      "are dropped", "From 0 to 1. For templates whose reply has segments.").as_double();
  const int64_t timeout_s = declare("timeout_s", int64_t{60},
      "Seconds without data from the server before a request is abandoned", "").as_int();

  if (vad_threshold <= 0.0 || vad_threshold >= 1.0 || min_silence_ms <= 0 ||
    min_speech_ms < 0 || speech_pad_ms < 0 || max_segment_s < 1.0 || max_segment_s > 600.0 ||
    partial_interval_s < 0.0 || timeout_s < 1 || no_speech_threshold < 0.0 ||
    no_speech_threshold > 1.0)
  {
    return name + ": invalid parameters: vad_threshold must be between 0 and 1, "
           "min_silence_ms positive, max_segment_s from 1 to 600, timeout_s at least 1, "
           "no_speech_threshold from 0 to 1, and the others not negative";
  }
  std::error_code exists_error;
  if (!std::filesystem::exists(template_path_, exists_error)) {
    return "template " + template_path_.string() + " does not exist";
  }

  if (auto error = load_detector(node, vad)) {
    return error;
  }
  auto samples = [](double seconds) {return static_cast<int64_t>(seconds * SAMPLERATE);};
  auto & segmenter = settings_.segmenter;
  segmenter.window = static_cast<int64_t>(detector_->window());
  segmenter.threshold = static_cast<float>(vad_threshold);
  segmenter.min_silence = samples(static_cast<double>(min_silence_ms) / 1000.0);
  segmenter.min_speech = samples(static_cast<double>(min_speech_ms) / 1000.0);
  segmenter.pad = samples(static_cast<double>(speech_pad_ms) / 1000.0);
  segmenter.max_speech = std::max(samples(max_segment_s) - 2 * segmenter.pad, segmenter.window);
  segmenter.partial_interval = samples(partial_interval_s);
  settings_.limits.stall_timeout_s = static_cast<long>(timeout_s);
  settings_.no_speech_threshold = static_cast<float>(no_speech_threshold);
  RCLCPP_INFO(engine_logger(), "Speech-to-text provider %s finds speech with the %s voice "
    "activity detector", name.c_str(), detector_name_.c_str());
  return std::nullopt;
}

std::optional<std::string> HttpSttEngine::load_detector(
  rclcpp::Node & node, const std::string & name)
{
  // pluginlib's loader is not documented as safe to use from several threads, and engines are
  // initialized from the threads of their streams
  static std::mutex loader_mutex;
  std::lock_guard<std::mutex> lock(loader_mutex);

  std::shared_ptr<pluginlib::ClassLoader<VoiceDetector>> loader;
  if (name != EnergyVoiceDetector::NAME) {
    try {
      loader = std::make_shared<pluginlib::ClassLoader<VoiceDetector>>(
        "audio2_stream", "audio2_stream::VoiceDetector");
    } catch (const std::exception & e) {
      if (!name.empty()) {
        return std::string("cannot look for voice activity detectors: ") + e.what();
      }
    }
  }

  const std::string wanted = !name.empty() ? name :
    (loader && loader->isClassAvailable(PREFERRED_DETECTOR) ?
    PREFERRED_DETECTOR : EnergyVoiceDetector::NAME);
  if (wanted != EnergyVoiceDetector::NAME) {
    std::optional<std::string> error;
    if (!loader || !loader->isClassAvailable(wanted)) {
      std::string installed = EnergyVoiceDetector::NAME;
      if (loader) {
        for (const auto & declared : loader->getDeclaredClasses()) {
          installed += ", " + declared;
        }
      }
      error = "voice activity detector " + wanted + " is not installed. Installed: " + installed;
    } else {
      try {
        DetectorPtr detector = loader->createUniqueInstance(wanted);
        error = detector->initialize(node, wanted);
        if (!error) {
          detector_name_ = wanted;
          loader_ = loader;
          detector_ = std::move(detector);
          return std::nullopt;
        }
      } catch (const std::exception & e) {
        error = "cannot load voice activity detector " + wanted + ": " + e.what();
      }
    }
    if (!name.empty()) {
      return error;
    }
    RCLCPP_WARN(engine_logger(), "Speech-to-text provider %s: %s. Using the energy voice "
      "activity detector instead", name_.c_str(), error->c_str());
  }

  auto energy = std::make_unique<EnergyVoiceDetector>();
  if (auto error = energy->initialize(node, EnergyVoiceDetector::NAME)) {
    return error;
  }
  detector_name_ = EnergyVoiceDetector::NAME;
  detector_ = DetectorPtr(energy.release(), [](VoiceDetector * detector) {delete detector;});
  return std::nullopt;
}

void HttpSttEngine::configure(const HttpSttSettings & settings, DetectorPtr detector)
{
  settings_ = settings;
  settings_.segmenter.window = static_cast<int64_t>(detector->window());
  detector_ = std::move(detector);
  detector_name_ = "given";
}

std::unique_ptr<SttSession> HttpSttEngine::start(
  const SttParams & params, const ResultCallback & on_result, const std::atomic<bool> & stop,
  std::string & error)
{
  if (!detector_) {
    error = "the engine is not initialized";
    return nullptr;
  }
  auto detector = detector_->start(error);
  if (!detector) {
    return nullptr;
  }
  return std::make_unique<Session>(*this, std::move(detector), params, on_result, stop);
}

std::optional<std::string> HttpSttEngine::transcribe(
  const float * samples, std::size_t count, const SttParams & params,
  const std::atomic<bool> & stop, Transcription & result) const
{
  nlohmann::json vars;
  if (!params.model.empty()) {
    vars["model"] = http::json_string_contents(params.model);
  }
  if (!params.language.empty()) {
    vars["language"] = http::json_string_contents(params.language);
  }
  // Read for each request, so that a new prompt applies to the next piece of speech
  if (params.prompt) {
    const std::string prompt = params.prompt();
    if (!prompt.empty()) {
      vars["prompt"] = http::json_string_contents(prompt);
    }
  }
  nlohmann::json request;
  if (auto error = http::render_template(template_path_, vars, request)) {
    return error;
  }
  if (!request.is_object() || !request.contains("url") || !request["url"].is_string()) {
    return std::string("Template rendering failed: url is not a string");
  }
  const auto headers_json = request.value("headers", nlohmann::json::array());
  const auto fields_json = request.value("fields", nlohmann::json::object());
  const auto file_field = request.value("file_field", nlohmann::json("file"));
  const auto reply_json = request.value("reply", nlohmann::json::object());
  if (!headers_json.is_array()) {
    return std::string("Template rendering failed: headers is not an array");
  }
  if (!fields_json.is_object()) {
    return std::string("Template rendering failed: fields is not an object");
  }
  if (!file_field.is_string()) {
    return std::string("Template rendering failed: file_field is not a string");
  }
  ReplyFormat format;
  if (!reply_json.is_object()) {
    return std::string("Template rendering failed: reply is not an object");
  }
  for (auto [key, place] : {std::pair{"text", &format.text},
      std::pair{"language", &format.language}, std::pair{"segments", &format.segments}})
  {
    if (const auto found = reply_json.find(key); found != reply_json.end()) {
      if (!found->is_string()) {
        return "Template rendering failed: reply's " + std::string(key) + " is not a string";
      }
      *place = found->get<std::string>();
    }
  }
  std::vector<std::string> header_lines;
  for (const auto & header : headers_json) {
    if (!header.is_string()) {
      return std::string("Template rendering failed: a header is not a string");
    }
    header_lines.push_back(header.get<std::string>());
  }
  if (has_header(header_lines, "Content-Type")) {
    return std::string("Template rendering failed: the Content-Type header is set by the engine "
             "(multipart/form-data), not the template");
  }
  // Each field, unless it is empty or null
  std::vector<std::pair<std::string, std::string>> fields;
  for (const auto & [field, value] : fields_json.items()) {
    std::string error;
    auto rendered = field_value(value, error);
    if (!error.empty()) {
      std::string message = "Template rendering failed: field " + field;
      message += ' ';
      message += error;
      return message;
    }
    if (rendered && !rendered->empty()) {
      fields.emplace_back(field, *rendered);
    }
  }

  const std::vector<uint8_t> wav = encode_wav16(samples, count, SAMPLERATE);
  // Declared before the header list and form, so that they are freed before the handle is
  // returned to the pool
  const auto lease = curl_pool_.acquire();
  CURL * curl = lease.get();
  if (!curl) {
    return std::string("Failed to initialize CURL");
  }
  const std::string url = request["url"].get<std::string>();
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  // Without "Expect: 100-continue", for which curl would wait up to a second before sending
  // the audio to a server that does not answer it
  if (!has_header(header_lines, "Expect")) {
    header_lines.emplace_back("Expect:");
  }
  http::CurlSlist header_list;
  for (const auto & header : header_lines) {
    http::append_header(header_list, header);
  }
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, header_list.get());
  const http::CurlMime form_owner(curl_mime_init(curl));
  auto * form = static_cast<curl_mime *>(form_owner.get());
  for (const auto & [field, value] : fields) {
    curl_mimepart * part = curl_mime_addpart(form);
    curl_mime_name(part, field.c_str());
    curl_mime_data(part, value.c_str(), value.size());
  }
  curl_mimepart * file = curl_mime_addpart(form);
  curl_mime_name(file, file_field.get<std::string>().c_str());
  curl_mime_filename(file, "speech.wav");
  curl_mime_type(file, "audio/wav");
  curl_mime_data(file, reinterpret_cast<const char *>(wav.data()), wav.size());
  curl_easy_setopt(curl, CURLOPT_MIMEPOST, form);

  RCLCPP_DEBUG(engine_logger(), "Sending %.2f s of speech to %s",
    static_cast<double>(count) / SAMPLERATE, url.c_str());
  std::vector<uint8_t> reply;
  long http_code = 0;
  auto error = http::perform(curl, settings_.limits, stop, reply, http_code);

  if (stop.load()) {
    return std::nullopt;
  }
  if (error) {
    return error;
  }
  if (http_code != 200) {
    return http_error_message(http_code, reply);
  }
  return parse_transcription(reply, format, settings_.no_speech_threshold, result);
}

}  // namespace audio2_stream
