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

#include "SherpaSttEngine.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "audio2_stream/ament_index.hpp"
#include "SchemaErrorFilter.hpp"
#include "sherpa-onnx/c-api/cxx-api.h"

#ifdef _WIN32
#include <windows.h>
#endif

namespace audio2_sherpa_stt
{

namespace sherpa = sherpa_onnx::cxx;

namespace
{

const rclcpp::Logger & engine_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_sherpa_stt");
  return logger;
}

std::string trim(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t\n\r");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = text.find_last_not_of(" \t\n\r");
  return text.substr(first, last - first + 1);
}

// The number of a key in a result's JSON, such as "start_time": 1.20; or fallback
double json_number(const std::string & json, const std::string & key, double fallback)
{
  const auto at = json.find("\"" + key + "\"");
  if (at == std::string::npos) {
    return fallback;
  }
  const auto colon = json.find(':', at);
  if (colon == std::string::npos) {
    return fallback;
  }
  const char * start = json.c_str() + colon + 1;
  char * end = nullptr;
  const double value = std::strtod(start, &end);
  return end == start ? fallback : value;
}

// The language of a result: the one the model gives, as SenseVoice does ("<|en|>"), else the
// model's only language, if it has one
std::string language_of(const std::string & given, const ModelInfo & model)
{
  std::string language = given;
  language.erase(std::remove_if(language.begin(), language.end(),
    [](char c) {return c == '<' || c == '>' || c == '|';}), language.end());
  if (!language.empty()) {
    return language;
  }
  return model.languages.size() == 1 ? model.languages.front() : "";
}

// The provider string for sherpa-onnx: the provider with this package's ONNX Runtime options
// (config/onnxruntime.config: threads that wait sleep rather than spin), unless it names a
// configuration of its own ("cuda:FILE")
std::string provider_with_options(const std::string & provider)
{
  if (provider.find(':') != std::string::npos) {
    return provider;
  }
  static const std::string options = [] {
      try {
        const auto path = audio2_stream::ament_index::package_share_path("audio2_sherpa_stt") /
          "config" / "onnxruntime.config";
        if (std::filesystem::is_regular_file(path)) {
          return path.string();
        }
      } catch (const std::exception &) {
      }
      RCLCPP_WARN(engine_logger(), "Cannot find audio2_sherpa_stt's config/onnxruntime.config: "
      "ONNX Runtime's threads will busy-wait, using more CPU");
      return std::string();
    }();
  return options.empty() ? provider : provider + ":" + options;
}

// On Windows, load sherpa_onnx_vendor's ONNX Runtime, by its path, before sherpa-onnx is first
// used; an error message if it cannot be. sherpa-onnx-c-api.dll asks for onnxruntime.dll by
// name, and Windows looks in System32 before PATH, where Windows ships an old ONNX Runtime of
// its own that sherpa-onnx cannot use (it fails to load, with error 193). A DLL already loaded
// is used in place of searching, so this one is, once loaded. For that to come first,
// sherpa-onnx's DLLs are delay-loaded (CMakeLists.txt): they load at the first call into them.
std::optional<std::string> load_onnxruntime()
{
#ifdef _WIN32
  static const std::optional<std::string> error = []() -> std::optional<std::string> {
      std::filesystem::path path;
      try {
        path = std::filesystem::path(ament_index_cpp::get_package_prefix("sherpa_onnx_vendor")) /
          "bin" / "onnxruntime.dll";
      } catch (const std::exception & e) {
        return std::string("cannot find sherpa_onnx_vendor's ONNX Runtime: ") + e.what();
      }
      // Another onnxruntime.dll already loaded would be the one sherpa-onnx gets
      if (HMODULE loaded = GetModuleHandleW(L"onnxruntime.dll")) {
        wchar_t name[MAX_PATH];
        const DWORD length = GetModuleFileNameW(loaded, name, MAX_PATH);
        std::error_code ec;
        if (length == 0 || !std::filesystem::equivalent(std::filesystem::path(name), path, ec)) {
          return "another ONNX Runtime, " + std::filesystem::path(name).string() +
                 ", is already loaded in this process, in place of sherpa_onnx_vendor's " +
                 path.string();
        }
        return std::nullopt;
      }
      // Its own dependencies are looked for in its folder first
      if (!LoadLibraryExW(path.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH)) {
        return "cannot load sherpa_onnx_vendor's ONNX Runtime " + path.string() +
               ": Windows error " + std::to_string(GetLastError());
      }
      return std::nullopt;
    }();
  return error;
#else
  return std::nullopt;
#endif
}

// Whether a model's tokens file has no lower case letters, as for models trained on upper case
// text (the LibriSpeech Zipformers), whose hotwords must be upper case too. Special tokens, such
// as <blk> and #0, are not text.
bool tokens_upper_case(const std::string & tokens_path)
{
  std::ifstream in(tokens_path);
  std::string token;
  std::string id;
  bool any_letter = false;
  while (in >> token >> id) {
    if (token[0] == '<' || token[0] == '#') {
      continue;
    }
    for (unsigned char c : token) {
      if (std::islower(c)) {
        return false;
      }
      any_letter = any_letter || std::isupper(c);
    }
  }
  return any_letter;
}

}  // namespace

std::optional<std::string> hotwords_text(
  const ModelInfo & model, const std::string & tokens_path,
  const std::vector<std::string> & hotwords, std::string & text)
{
  text.clear();
  if (hotwords.empty()) {
    return std::nullopt;
  }
  if (model.kind != "online-transducer") {
    return "hotwords need a streaming transducer model, such as zipformer-en; " + model.name +
           " is " + model.kind;
  }
  if (model.bpe_vocab.empty()) {
    return "hotwords need a bpe_vocab for model " + model.name + " in the model catalog";
  }
  std::error_code ec;
  if (!std::filesystem::is_regular_file(model.bpe_vocab, ec)) {
    return "the bpe_vocab of model " + model.name + ", " + model.bpe_vocab + ", is missing";
  }
  const bool upper = tokens_upper_case(tokens_path);
  for (const auto & hotword : hotwords) {
    // Words, then optionally :SCORE
    std::istringstream fields(hotword);
    std::string line;
    bool scored = false;
    for (std::string field; fields >> field; ) {
      if (scored) {
        return "a hotword's score must come last: " + hotword;
      }
      if (field[0] == ':') {
        char * end = nullptr;
        const double score = std::strtod(field.c_str() + 1, &end);
        if (line.empty() || end == field.c_str() + 1 || *end != '\0' || !(score > 0.0)) {
          return "a hotword is words, then optionally :SCORE, a positive number: " + hotword;
        }
        scored = true;
      } else if (upper) {
        std::transform(field.begin(), field.end(), field.begin(),
          [](unsigned char c) {return static_cast<char>(std::toupper(c));});
      }
      line += (line.empty() ? "" : " ") + field;
    }
    if (!line.empty()) {
      text += line + "\n";
    }
  }
  return std::nullopt;
}

namespace
{

std::string path_of(const ModelPaths & paths, const std::string & role)
{
  const auto it = paths.find(role);
  return it == paths.end() ? "" : it->second;
}

// A voice activity detector, as settings describe it; its Get() is null if it cannot be made
sherpa::VoiceActivityDetector make_vad(const SherpaSettings & settings)
{
  sherpa::VadModelConfig config;
  config.silero_vad.model = path_of(settings.vad_paths, "model");
  config.silero_vad.threshold = settings.vad_threshold;
  config.silero_vad.min_silence_duration = settings.min_silence_s;
  config.silero_vad.min_speech_duration = settings.min_speech_s;
  config.silero_vad.window_size = SherpaSttEngine::VAD_WINDOW;
  config.silero_vad.max_speech_duration = settings.max_speech_s;
  config.sample_rate = SherpaSttEngine::SAMPLERATE;
  config.num_threads = 1;
  config.provider = provider_with_options("cpu");
  // It keeps the speech going on, which may go some way past max_speech_s before a pause
  const float buffer_seconds = 2.0f * settings.max_speech_s + 10.0f;
  return sherpa::VoiceActivityDetector::Create(config, buffer_seconds);
}

}  // namespace

// A streaming model: all the audio goes to the recognizer, which says where utterances end
// (its endpoint rules)
class SherpaSttEngine::OnlineSession : public audio2_stream::SttSession
{
public:
  OnlineSession(SherpaSttEngine & engine, ResultCallback on_result, const std::atomic<bool> & stop)
  : engine_(engine),
    recognizer_(*engine.online_),
    stream_(recognizer_.CreateStream()),
    on_result_(std::move(on_result)),
    stop_(stop),
    partial_samples_(static_cast<int64_t>(engine.settings_.partial_interval_s * SAMPLERATE))
  {
  }

  std::optional<std::string> feed(const float * samples, std::size_t frames) override
  {
    stream_.AcceptWaveform(SAMPLERATE, samples, static_cast<int32_t>(frames));
    fed_ += static_cast<int64_t>(frames);
    decode();
    return std::nullopt;
  }

  std::optional<std::string> finish() override
  {
    // Padding lets the recognizer see the end of the last word: it looks a little ahead
    std::vector<float> padding(SAMPLERATE / 2, 0.0f);
    stream_.AcceptWaveform(SAMPLERATE, padding.data(), static_cast<int32_t>(padding.size()));
    stream_.InputFinished();
    decode();
    if (!stop_) {
      publish(recognizer_.GetResult(&stream_), true);
    }
    return std::nullopt;
  }

private:
  void decode()
  {
    // An endpoint is looked for after each piece decoded, so that a long feed holding the end
    // of one utterance and the start of the next keeps them apart
    while (recognizer_.IsReady(&stream_)) {
      if (stop_) {
        return;
      }
      recognizer_.Decode(&stream_);
      if (recognizer_.IsEndpoint(&stream_)) {
        publish(recognizer_.GetResult(&stream_), true);
        recognizer_.Reset(&stream_);
        last_partial_.clear();
      }
    }
    if (partial_samples_ > 0 && fed_ - last_partial_at_ >= partial_samples_) {
      auto result = recognizer_.GetResult(&stream_);
      const std::string text = trim(result.text);
      if (!text.empty() && text != last_partial_) {
        last_partial_ = text;
        last_partial_at_ = fed_;
        publish(result, false);
      }
    }
  }

  void publish(const sherpa::OnlineRecognizerResult & result, bool is_final)
  {
    audio2_stream::SttTranscript transcript;
    transcript.text = trim(result.text);
    if (transcript.text.empty()) {
      return;
    }
    transcript.is_final = is_final;
    // Token times are from the start of the utterance, which starts at start_time
    const double now = static_cast<double>(fed_) / SAMPLERATE;
    const double start = json_number(result.json, "start_time", 0.0);
    if (!result.timestamps.empty()) {
      transcript.start_seconds = start + result.timestamps.front();
      // A token's time is when it starts: allow for the last one to be spoken
      transcript.end_seconds = std::min(now, start + result.timestamps.back() + 0.3);
    } else {
      transcript.start_seconds = start;
      transcript.end_seconds = now;
    }
    transcript.start_seconds = std::max(transcript.start_seconds, 0.0);
    transcript.end_seconds = std::max(transcript.end_seconds, transcript.start_seconds);
    transcript.language = language_of("", engine_.settings_.model);
    on_result_(transcript);
  }

  SherpaSttEngine & engine_;
  const sherpa::OnlineRecognizer & recognizer_;
  sherpa::OnlineStream stream_;
  ResultCallback on_result_;
  const std::atomic<bool> & stop_;
  const int64_t partial_samples_;
  // Samples fed so far
  int64_t fed_ = 0;
  std::string last_partial_;
  int64_t last_partial_at_ = 0;
};

// An offline model: the voice activity detector finds utterances, each transcribed when it ends
// (and, with partial_interval_s, as it goes on)
class SherpaSttEngine::OfflineSession : public audio2_stream::SttSession
{
public:
  OfflineSession(
    SherpaSttEngine & engine, sherpa::VoiceActivityDetector vad, ResultCallback on_result,
    const std::atomic<bool> & stop)
  : engine_(engine),
    recognizer_(*engine.offline_),
    vad_(std::move(vad)),
    on_result_(std::move(on_result)),
    stop_(stop),
    partial_samples_(static_cast<int64_t>(engine.settings_.partial_interval_s * SAMPLERATE)),
    // The voice activity detector starts speech this much before it is sure of it
    lead_(2 * VAD_WINDOW + static_cast<int64_t>(engine.settings_.min_speech_s * SAMPLERATE))
  {
  }

  std::optional<std::string> feed(const float * samples, std::size_t frames) override
  {
    pending_.insert(pending_.end(), samples, samples + frames);
    std::size_t used = 0;
    // The detector judges each call as a whole, so it is given one window at a time
    for (; used + VAD_WINDOW <= pending_.size() && !stop_; used += VAD_WINDOW) {
      window(pending_.data() + used);
    }
    pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(used));
    return std::nullopt;
  }

  std::optional<std::string> finish() override
  {
    if (stop_) {
      return std::nullopt;
    }
    if (!pending_.empty()) {
      vad_.AcceptWaveform(pending_.data(), static_cast<int32_t>(pending_.size()));
      fed_ += static_cast<int64_t>(pending_.size());
      pending_.clear();
    }
    vad_.Flush();
    transcribe_segments();
    return std::nullopt;
  }

private:
  void window(const float * samples)
  {
    vad_.AcceptWaveform(samples, VAD_WINDOW);
    fed_ += VAD_WINDOW;
    if (partial_samples_ > 0) {
      keep_for_partials(samples);
    }
    transcribe_segments();
  }

  // Keep the audio of the speech going on, to transcribe it for partial results
  void keep_for_partials(const float * samples)
  {
    audio_.insert(audio_.end(), samples, samples + VAD_WINDOW);
    if (!speaking_ && vad_.IsDetected()) {
      speaking_ = true;
      speech_start_ = std::max(base_, fed_ - lead_);
      next_partial_ = fed_ + partial_samples_;
    }
    if (speaking_ && fed_ >= next_partial_) {
      next_partial_ = fed_ + partial_samples_;
      const auto from = static_cast<std::size_t>(speech_start_ - base_);
      transcribe(audio_.data() + from, audio_.size() - from, speech_start_, false);
    }
    if (!speaking_) {
      // Keep only what speech that starts now could start with
      const auto size = static_cast<int64_t>(audio_.size());
      const int64_t drop = size - std::min(lead_ + VAD_WINDOW, size);
      if (drop >= SAMPLERATE) {
        audio_.erase(audio_.begin(), audio_.begin() + drop);
        base_ += drop;
      }
    }
  }

  void transcribe_segments()
  {
    while (!vad_.IsEmpty()) {
      const sherpa::SpeechSegment segment = vad_.Front();
      vad_.Pop();
      if (!stop_) {
        transcribe(segment.samples.data(), segment.samples.size(), segment.start, true);
      }
      speaking_ = false;
    }
  }

  void transcribe(const float * samples, std::size_t count, int64_t start, bool is_final)
  {
    if (count == 0) {
      return;
    }
    sherpa::OfflineStream stream = recognizer_.CreateStream();
    stream.AcceptWaveform(SAMPLERATE, samples, static_cast<int32_t>(count));
    recognizer_.Decode(&stream);
    const sherpa::OfflineRecognizerResult result = recognizer_.GetResult(&stream);

    audio2_stream::SttTranscript transcript;
    transcript.text = trim(result.text);
    if (transcript.text.empty()) {
      return;
    }
    transcript.is_final = is_final;
    transcript.start_seconds = static_cast<double>(start) / SAMPLERATE;
    transcript.end_seconds = static_cast<double>(start + static_cast<int64_t>(count)) /
      SAMPLERATE;
    transcript.language = language_of(result.lang, engine_.settings_.model);
    on_result_(transcript);
  }

  SherpaSttEngine & engine_;
  const sherpa::OfflineRecognizer & recognizer_;
  sherpa::VoiceActivityDetector vad_;
  ResultCallback on_result_;
  const std::atomic<bool> & stop_;
  const int64_t partial_samples_;
  const int64_t lead_;
  // Audio not yet a whole window
  std::vector<float> pending_;
  // Samples given to the detector so far
  int64_t fed_ = 0;

  // For partial results: audio from sample base_ on, and the speech going on, if any
  std::vector<float> audio_;
  int64_t base_ = 0;
  bool speaking_ = false;
  int64_t speech_start_ = 0;
  int64_t next_partial_ = 0;
};

SherpaSttEngine::SherpaSttEngine() = default;

SherpaSttEngine::~SherpaSttEngine() = default;

std::optional<std::string> SherpaSttEngine::initialize(
  rclcpp::Node & node,
  const std::string & name)
{
  auto declare = [&](const std::string & parameter, auto value, const char * description,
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

  std::string model = declare("model", std::string(),
      "Speech recognition model: a name from the model catalog, such as moonshine-tiny-en or "
      "zipformer-en",
      "Empty for the node's stt_model parameter, or if that is empty too, the first model "
      "installed with sherpa_onnx_vendor, or moonshine-tiny-en.").as_string();
  if (model.empty() && node.has_parameter("stt_model")) {
    model = node.get_parameter("stt_model").as_string();
  }
  if (model.empty()) {
    model = default_model();
  }
  const std::string models_file = declare("models_file", std::string(),
      "A model catalog of your own, whose models are added to those of sherpa_onnx_vendor",
      "In the format of sherpa_onnx_vendor's models.txt. Empty for none.").as_string();
  const std::string vad_model = declare("vad_model", std::string(DEFAULT_VAD_MODEL),
      "Voice activity detection model, for offline models: a name from the model catalog",
      "").as_string();
  const bool download = declare("download", true,
      "Download models that are not installed when they are first used",
      "Into cache_dir, from the pinned sources of the model catalog.").as_bool();
  const std::string cache_dir = declare("cache_dir", std::string(DEFAULT_CACHE_DIR),
      "Folder of downloaded models, also searched for models",
      "Relative to the node's working directory, unless absolute.").as_string();
  const auto default_threads = static_cast<int64_t>(
    std::clamp(std::thread::hardware_concurrency(), 1u, 4u));
  const int64_t threads = declare("threads", default_threads,
      "Threads used to recognize speech", "").as_int();
  const std::string provider = declare("provider", std::string("cpu"),
      "ONNX Runtime execution provider",
      "cpu, or cuda if sherpa_onnx_vendor was built with SHERPA_ONNX_VENDOR_GPU.").as_string();
  const std::string decoding_method = declare("decoding_method", std::string("greedy_search"),
      "How tokens are chosen", "greedy_search, or modified_beam_search for transducers "
      "(more accurate, and slower).").as_string();
  std::vector<std::string> hotwords = declare("hotwords", std::vector<std::string>{},
      "Phrases recognition is biased towards, such as names and commands",
      "Each words, then optionally :SCORE for its own boost. Streaming transducer models "
      "(zipformer-en, zipformer-en-20m) only; they then decode with modified_beam_search.")
    .as_string_array();
  const std::string hotwords_file = declare("hotwords_file", std::string(),
      "A file of more hotwords, a phrase a line, as for hotwords",
      "Blank lines and lines starting with # are skipped. Empty for none.").as_string();
  const double hotwords_score = declare("hotwords_score", 1.5,
      "How much hotwords are boosted, unless a phrase gives its own :SCORE",
      "Positive; larger favors them more, at the risk of hearing them where they were not "
      "said.").as_double();
  const double vad_threshold = declare("vad_threshold", 0.5,
      "Probability of speech above which audio is speech, for offline models",
      "From 0 to 1.").as_double();
  const int64_t min_silence_ms = declare("min_silence_ms", int64_t{500},
      "Pause that ends a piece of speech, for offline models, in milliseconds",
      "Each piece of speech is transcribed when it ends.").as_int();
  const int64_t min_speech_ms = declare("min_speech_ms", int64_t{250},
      "Shortest speech transcribed, for offline models, in milliseconds", "").as_int();
  const double max_segment_s = declare("max_segment_s", 20.0,
      "Speech longer than this is split, for offline models, in seconds",
      "At the next short pause.").as_double();
  const int64_t endpoint_silence_ms = declare("endpoint_silence_ms", int64_t{800},
      "Pause after speech that ends an utterance, for streaming models, in milliseconds",
      "").as_int();
  const double max_utterance_s = declare("max_utterance_s", 20.0,
      "Longest utterance, for streaming models, in seconds", "").as_double();
  const double partial_interval_s = declare("partial_interval_s", 0.0,
      "How often to report speech still going on as a partial result, in seconds",
      "0 for only final results. For offline models, each partial result transcribes the "
      "speech so far.").as_double();

  if (threads < 1 || vad_threshold <= 0.0 || vad_threshold >= 1.0 || min_silence_ms <= 0 ||
    min_speech_ms < 0 || max_segment_s <= 1.0 || endpoint_silence_ms <= 0 ||
    max_utterance_s <= 1.0 || partial_interval_s < 0.0)
  {
    return std::string("invalid sherpa parameters: threads must be at least 1, vad_threshold "
             "between 0 and 1, min_silence_ms and endpoint_silence_ms positive, max_segment_s "
             "and max_utterance_s more than 1, and the others not negative");
  }
  if (!(hotwords_score > 0.0)) {
    return std::string("invalid sherpa.hotwords_score: it must be positive");
  }
  if (!hotwords_file.empty()) {
    std::ifstream in(hotwords_file);
    if (!in) {
      return "cannot read sherpa.hotwords_file " + hotwords_file;
    }
    for (std::string line; std::getline(in, line); ) {
      const auto start = line.find_first_not_of(" \t\r");
      if (start != std::string::npos && line[start] != '#') {
        hotwords.push_back(line.substr(start));
      }
    }
  }
  if (decoding_method != "greedy_search" && decoding_method != "modified_beam_search") {
    return "invalid sherpa.decoding_method " + decoding_method +
           ": use greedy_search or modified_beam_search";
  }

  std::string error;
  auto catalog = ModelCatalog::installed(error);
  if (!catalog) {
    return error;
  }
  if (!models_file.empty()) {
    auto own = ModelCatalog::read(models_file, error);
    if (!own) {
      return error;
    }
    catalog->merge(*own);
  }
  const ModelInfo * info = catalog->find(model);
  if (!info || info->is_vad()) {
    return "there is no sherpa model " + model + ". The models are " + catalog->names() +
           " (sherpa_onnx_vendor's models.txt" +
           (models_file.empty() ? std::string(")") : ", and " + models_file + ")");
  }

  ModelSearch search;
  search.cache_dir = cache_dir;
  search.download = download;
  // Stop a download when the node shuts down
  search.abort = [context = node.get_node_base_interface()->get_context()](std::uint64_t) {
      return !context->is_valid();
    };

  SherpaSettings settings;
  settings.model = *info;
  auto paths = find_model(*info, search, error);
  if (!paths) {
    return error;
  }
  settings.paths = *paths;
  if (!info->streaming()) {
    const ModelInfo * vad = catalog->find(vad_model);
    if (!vad || !vad->is_vad()) {
      return "there is no voice activity detection model " + vad_model;
    }
    auto vad_paths = find_model(*vad, search, error);
    if (!vad_paths) {
      return error;
    }
    settings.vad_paths = *vad_paths;
  }
  settings.threads = static_cast<int>(threads);
  settings.provider = provider;
  settings.decoding_method = decoding_method;
  settings.hotwords = hotwords;
  settings.hotwords_score = static_cast<float>(hotwords_score);
  settings.vad_threshold = static_cast<float>(vad_threshold);
  settings.min_silence_s = static_cast<float>(min_silence_ms / 1000.0);
  settings.min_speech_s = static_cast<float>(min_speech_ms / 1000.0);
  settings.max_speech_s = static_cast<float>(max_segment_s);
  settings.endpoint_silence_s = static_cast<float>(endpoint_silence_ms / 1000.0);
  settings.max_utterance_s = static_cast<float>(max_utterance_s);
  settings.partial_interval_s = partial_interval_s;
  return load(settings);
}

std::optional<std::string> SherpaSttEngine::load(const SherpaSettings & settings)
{
  if (auto problem = check_model(settings.model)) {
    return problem;
  }
  // Before the first call into sherpa-onnx
  if (auto problem = load_onnxruntime()) {
    return problem;
  }
  // Before the first model loads, which is when Debian's ONNX Runtime prints them
  filter_schema_errors();
  settings_ = settings;
  online_.reset();
  offline_.reset();
  const ModelInfo & model = settings.model;
  const ModelPaths & paths = settings.paths;
  auto path = [&paths](const char * role) {return path_of(paths, role);};
  RCLCPP_INFO(engine_logger(), "Loading sherpa-onnx model %s (%s)", model.name.c_str(),
    model.kind.c_str());
  // Fails for a model that cannot use hotwords, rather than ignoring them
  std::string hotwords;
  if (auto problem = hotwords_text(model, path("tokens"), settings.hotwords, hotwords)) {
    return problem;
  }

  if (model.streaming()) {
    sherpa::OnlineRecognizerConfig config;
    config.feat_config.sample_rate = SAMPLERATE;
    auto & m = config.model_config;
    m.tokens = path("tokens");
    m.num_threads = settings.threads;
    m.provider = provider_with_options(settings.provider);
    if (model.kind == "online-transducer") {
      m.transducer.encoder = path("encoder");
      m.transducer.decoder = path("decoder");
      m.transducer.joiner = path("joiner");
    } else if (model.kind == "online-zipformer2-ctc") {
      m.zipformer2_ctc.model = path("model");
    } else if (model.kind == "online-paraformer") {
      m.paraformer.encoder = path("encoder");
      m.paraformer.decoder = path("decoder");
    }
    config.decoding_method = settings.decoding_method;
    if (!hotwords.empty()) {
      // sherpa-onnx encodes hotwords into tokens only for beam search
      if (config.decoding_method != "modified_beam_search") {
        RCLCPP_INFO(engine_logger(), "Decoding with modified_beam_search, which hotwords need");
        config.decoding_method = "modified_beam_search";
        settings_.decoding_method = config.decoding_method;
      }
      m.modeling_unit = "bpe";
      m.bpe_vocab = model.bpe_vocab;
      config.hotwords_buf = hotwords;
      config.hotwords_score = settings.hotwords_score;
      std::string list = hotwords;
      std::replace(list.begin(), list.end(), '\n', ';');
      RCLCPP_INFO(engine_logger(), "Hotwords (score %.2f): %s", settings.hotwords_score,
        list.c_str());
    }
    config.enable_endpoint = true;
    // Rule 1: a long pause with nothing recognized; rule 2: a pause after speech; rule 3: speech
    // that has gone on too long
    config.rule1_min_trailing_silence = std::max(2.4f, settings.endpoint_silence_s);
    config.rule2_min_trailing_silence = settings.endpoint_silence_s;
    config.rule3_min_utterance_length = settings.max_utterance_s;
    online_ = std::make_unique<sherpa::OnlineRecognizer>(sherpa::OnlineRecognizer::Create(config));
    if (!online_->Get()) {
      online_.reset();
      return "sherpa-onnx cannot load model " + model.name + " (its log above says why)";
    }
    return std::nullopt;
  }

  sherpa::OfflineRecognizerConfig config;
  config.feat_config.sample_rate = SAMPLERATE;
  auto & m = config.model_config;
  m.tokens = path("tokens");
  m.num_threads = settings.threads;
  m.provider = provider_with_options(settings.provider);
  if (model.kind == "offline-moonshine") {
    m.moonshine.preprocessor = path("preprocessor");
    m.moonshine.encoder = path("encoder");
    m.moonshine.uncached_decoder = path("uncached_decoder");
    m.moonshine.cached_decoder = path("cached_decoder");
    m.moonshine.merged_decoder = path("merged_decoder");
  } else if (model.kind == "offline-transducer" || model.kind == "offline-nemo-transducer") {
    m.transducer.encoder = path("encoder");
    m.transducer.decoder = path("decoder");
    m.transducer.joiner = path("joiner");
    if (model.kind == "offline-nemo-transducer") {
      m.model_type = "nemo_transducer";
    }
  } else if (model.kind == "offline-nemo-ctc") {
    m.nemo_ctc.model = path("model");
  } else if (model.kind == "offline-whisper") {
    m.whisper.encoder = path("encoder");
    m.whisper.decoder = path("decoder");
  } else if (model.kind == "offline-sense-voice") {
    m.sense_voice.model = path("model");
    m.sense_voice.use_itn = true;
  } else if (model.kind == "offline-paraformer") {
    m.paraformer.model = path("model");
  }
  config.decoding_method = settings.decoding_method;
  offline_ = std::make_unique<sherpa::OfflineRecognizer>(
    sherpa::OfflineRecognizer::Create(config));
  if (!offline_->Get()) {
    offline_.reset();
    return "sherpa-onnx cannot load model " + model.name + " (its log above says why)";
  }

  // A voice activity detector is made for each session; check now that one can be
  if (!make_vad(settings).Get()) {
    offline_.reset();
    return "sherpa-onnx cannot load the voice activity detection model " +
           path_of(settings.vad_paths, "model") + " (its log above says why)";
  }
  return std::nullopt;
}

std::unique_ptr<audio2_stream::SttSession> SherpaSttEngine::start(
  const audio2_stream::SttParams & params,
  const ResultCallback & on_result,
  const std::atomic<bool> & stop,
  std::string & error)
{
  if (!online_ && !offline_) {
    error = "the sherpa engine is not initialized";
    return nullptr;
  }
  const ModelInfo & model = settings_.model;
  if (!params.model.empty() && params.model != model.name) {
    RCLCPP_WARN(engine_logger(), "Using sherpa model %s, not %s: the model is chosen when the "
      "engine starts, by the sherpa.model or stt_model parameter",
      model.name.c_str(), params.model.c_str());
  }
  const auto & languages = model.languages;
  if (!params.language.empty() && params.language != "auto" && !languages.empty() &&
    std::find(languages.begin(), languages.end(), params.language) == languages.end())
  {
    std::string known;
    for (const auto & language : languages) {
      known += (known.empty() ? "" : " ") + language;
    }
    error = "sherpa model " + model.name + " does not know language " + params.language +
      "; it knows " + known;
    return nullptr;
  }
  if (online_) {
    return std::make_unique<OnlineSession>(*this, on_result, stop);
  }

  auto vad = make_vad(settings_);
  if (!vad.Get()) {
    error = "sherpa-onnx cannot load the voice activity detection model " +
      path_of(settings_.vad_paths, "model");
    return nullptr;
  }
  return std::make_unique<OfflineSession>(*this, std::move(vad), on_result, stop);
}

}  // namespace audio2_sherpa_stt
