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

#include "WhisperSttEngine.hpp"

#include <whisper.h>

#include <algorithm>
#include <cctype>
#include <climits>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ModelStore.hpp"

namespace audio2_whisper_stt
{

namespace
{

const rclcpp::Logger & engine_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_whisper_stt");
  return logger;
}

// whisper.cpp's and ggml's log, which is chatty at info level, as debug output of a logger
void log_whisper(ggml_log_level level, const char * text, void *)
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_whisper_stt.whisper_cpp");
  std::string message(text ? text : "");
  while (!message.empty() && (message.back() == '\n' || message.back() == '\r')) {
    message.pop_back();
  }
  if (message.empty()) {
    return;
  }
  switch (level) {
    case GGML_LOG_LEVEL_WARN:
      RCLCPP_WARN(logger, "%s", message.c_str());
      break;
    case GGML_LOG_LEVEL_ERROR:
      RCLCPP_ERROR(logger, "%s", message.c_str());
      break;
    default:
      RCLCPP_DEBUG(logger, "%s", message.c_str());
      break;
  }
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

// Whisper's notes for sounds that are not speech: "[BLANK_AUDIO]", "(wind blowing)"
bool is_sound_note(const std::string & text)
{
  return text.size() >= 2 &&
         ((text.front() == '[' && text.back() == ']') ||
         (text.front() == '(' && text.back() == ')') ||
         (text.front() == '*' && text.back() == '*'));
}

bool abort_requested(void * stop)
{
  return static_cast<const std::atomic<bool> *>(stop)->load();
}

}  // namespace

void route_whisper_log()
{
  static std::once_flag once;
  std::call_once(once, [] {whisper_log_set(log_whisper, nullptr);});
}

class WhisperSttEngine::Session : public audio2_stream::SttSession
{
public:
  // Whisper does poorly with very short audio, and refuses less than 100 ms: pad to this
  static constexpr int64_t MIN_TRANSCRIBE = SAMPLERATE;
  // Run the voice activity detector once this much audio is waiting (8 windows, 256 ms)
  static constexpr int64_t VAD_BATCH = 8 * VAD_WINDOW;
  // Discard audio no longer needed once this much has built up
  static constexpr int64_t TRIM = SAMPLERATE;

  Session(
    WhisperSttEngine & engine, std::string language, std::function<std::string()> prompt,
    ResultCallback on_result, const std::atomic<bool> & stop)
  : engine_(engine),
    language_(std::move(language)),
    prompt_(std::move(prompt)),
    on_result_(std::move(on_result)),
    stop_(stop),
    segmenter_(engine.settings_.segmenter)
  {
    whisper_vad_reset_state(engine_.vad_);
  }

  std::optional<std::string> feed(const float * samples, std::size_t frames) override
  {
    audio_.insert(audio_.end(), samples, samples + frames);
    return process(false);
  }

  std::optional<std::string> finish() override
  {
    if (auto err = process(true)) {
      return err;
    }
    std::vector<SpeechSegment> segments;
    segmenter_.finish(segments);
    return transcribe_all(segments);
  }

private:
  // Run the detector over the audio it has not seen, and transcribe the speech that ends. At
  // the end of the stream, a last partial window is padded with silence.
  std::optional<std::string> process(bool at_end)
  {
    const int64_t end = base_ + static_cast<int64_t>(audio_.size());
    int64_t waiting = end - segmenter_.position();
    if (!at_end && waiting < VAD_BATCH) {
      return std::nullopt;
    }
    if (at_end && waiting % VAD_WINDOW != 0) {
      audio_.resize(audio_.size() + (VAD_WINDOW - waiting % VAD_WINDOW), 0.0f);
      waiting += VAD_WINDOW - waiting % VAD_WINDOW;
    }
    const int64_t windows = waiting / VAD_WINDOW;
    if (windows == 0) {
      return std::nullopt;
    }
    const float * start = audio_.data() + (segmenter_.position() - base_);
    if (!whisper_vad_detect_speech_no_reset(engine_.vad_, start,
      static_cast<int>(windows * VAD_WINDOW)))
    {
      return std::string("voice activity detection failed");
    }
    if (whisper_vad_n_probs(engine_.vad_) != windows) {
      return std::string("voice activity detection gave an unexpected number of results");
    }
    // Copied, since transcribing does not keep the detector's results
    const float * probs = whisper_vad_probs(engine_.vad_);
    std::vector<float> probabilities(probs, probs + windows);

    std::vector<SpeechSegment> segments;
    for (float probability : probabilities) {
      segmenter_.push(probability, segments);
    }
    if (auto err = transcribe_all(segments)) {
      return err;
    }

    const int64_t keep = segmenter_.keep_from();
    if (keep - base_ >= TRIM) {
      audio_.erase(audio_.begin(), audio_.begin() + (keep - base_));
      base_ = keep;
    }
    return std::nullopt;
  }

  std::optional<std::string> transcribe_all(std::vector<SpeechSegment> & segments)
  {
    drop_superseded_partials(segments);
    for (const auto & segment : segments) {
      if (stop_) {
        return std::nullopt;
      }
      if (auto err = transcribe(segment)) {
        return err;
      }
    }
    return std::nullopt;
  }

  std::optional<std::string> transcribe(const SpeechSegment & segment)
  {
    const auto from = static_cast<std::size_t>(segment.start - base_);
    const auto to = static_cast<std::size_t>(segment.end - base_);
    std::vector<float> samples(audio_.begin() + from, audio_.begin() + to);
    if (static_cast<int64_t>(samples.size()) < MIN_TRANSCRIBE) {
      samples.resize(MIN_TRANSCRIBE, 0.0f);
    }

    const auto & settings = engine_.settings_;
    whisper_full_params params = whisper_full_default_params(WHISPER_SAMPLING_GREEDY);
    params.n_threads = settings.threads;
    params.print_special = false;
    params.print_progress = false;
    params.print_realtime = false;
    params.print_timestamps = false;
    params.translate = false;
    // Each piece of speech is transcribed on its own
    params.no_context = true;
    params.suppress_blank = true;
    params.suppress_nst = true;
    params.no_speech_thold = settings.no_speech_threshold;
    params.language = language_.c_str();
    params.detect_language = false;
    // Read for each piece of speech, so that a new prompt applies to the next one
    const std::string prompt = prompt_ ? prompt_() : std::string();
    if (!prompt.empty()) {
      params.initial_prompt = prompt.c_str();
    }
    params.abort_callback = abort_requested;
    params.abort_callback_user_data = const_cast<std::atomic<bool> *>(&stop_);

    whisper_context * context = engine_.context_;
    if (whisper_full(context, params, samples.data(), static_cast<int>(samples.size())) != 0) {
      if (stop_) {
        return std::nullopt;
      }
      return std::string("whisper failed to transcribe");
    }

    std::string text;
    double probability_sum = 0.0;
    int tokens = 0;
    const whisper_token eot = whisper_token_eot(context);
    const int count = whisper_full_n_segments(context);
    for (int i = 0; i < count; ++i) {
      if (whisper_full_get_segment_no_speech_prob(context, i) > settings.no_speech_threshold) {
        continue;
      }
      const std::string piece = trim(whisper_full_get_segment_text(context, i));
      if (piece.empty() || is_sound_note(piece)) {
        continue;
      }
      text += (text.empty() ? "" : " ") + piece;
      for (int j = 0; j < whisper_full_n_tokens(context, i); ++j) {
        if (whisper_full_get_token_id(context, i, j) < eot) {
          probability_sum += whisper_full_get_token_p(context, i, j);
          ++tokens;
        }
      }
    }
    if (text.empty()) {
      return std::nullopt;
    }

    audio2_stream::SttTranscript transcript;
    transcript.text = text;
    transcript.is_final = !segment.partial;
    transcript.start_seconds = static_cast<double>(segment.start) / SAMPLERATE;
    transcript.end_seconds = static_cast<double>(segment.end) / SAMPLERATE;
    const char * language = whisper_lang_str(whisper_full_lang_id(context));
    transcript.language = language ? language : "";
    transcript.confidence = tokens > 0 ? static_cast<float>(probability_sum / tokens) : -1.0f;
    on_result_(transcript);
    return std::nullopt;
  }

  WhisperSttEngine & engine_;
  std::string language_;
  std::function<std::string()> prompt_;
  ResultCallback on_result_;
  const std::atomic<bool> & stop_;
  SpeechSegmenter segmenter_;
  // Audio from sample base_ of the stream on
  std::vector<float> audio_;
  int64_t base_ = 0;
};

WhisperSttEngine::~WhisperSttEngine()
{
  if (vad_) {
    whisper_vad_free(vad_);
  }
  if (context_) {
    whisper_free(context_);
  }
}

std::optional<std::string> WhisperSttEngine::find_model(
  const std::string & name, std::string & error)
{
  return audio2_whisper_stt::find_model(name, ModelSearch{}, error);
}

std::optional<std::string> WhisperSttEngine::initialize(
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
      "Whisper model: a name such as base.en, or the path of a ggml model file",
      "Empty for the node's stt_model parameter, or if that is empty too, the model installed "
      "with whisper_cpp_vendor, or base.en.").as_string();
  if (model.empty() && node.has_parameter("stt_model")) {
    model = node.get_parameter("stt_model").as_string();
  }
  if (model.empty()) {
    model = default_model();
  }
  const std::string vad_model = declare("vad_model", std::string(),
      "Voice activity detection model: a name or the path of a ggml Silero model file",
      "Empty for Silero v6.2.0.").as_string();
  const bool download = declare("download", true,
      "Download models that are not installed when they are first used",
      "Into cache_dir, from the pinned Hugging Face revisions of whisper_cpp_vendor's "
      "model_sources.txt.").as_bool();
  const std::string cache_dir = declare("cache_dir", std::string(DEFAULT_CACHE_DIR),
      "Folder of downloaded models, also searched for models",
      "Relative to the node's working directory, unless absolute.").as_string();
  const auto default_threads = static_cast<int64_t>(
    std::clamp(std::thread::hardware_concurrency(), 1u, 4u));
  const int64_t threads = declare("threads", default_threads,
      "Threads used to transcribe", "").as_int();
  const bool use_gpu = declare("use_gpu", false,
      "Transcribe on the GPU", "Only if whisper_cpp_vendor was built with GPU support.").as_bool();
  const int64_t gpu_device = declare("gpu_device", int64_t{0},
      "Which GPU to transcribe on, when use_gpu is true", "Counting from 0.").as_int();
  const bool flash_attn = declare("flash_attn", true,
      "Use flash attention, which is usually faster", "").as_bool();
  const double vad_threshold = declare("vad_threshold", 0.5,
      "Probability of speech above which audio is speech", "From 0 to 1.").as_double();
  const int64_t min_silence_ms = declare("min_silence_ms", int64_t{500},
      "Silence that ends a piece of speech, in milliseconds",
      "Each piece of speech is transcribed when it ends.").as_int();
  const int64_t min_speech_ms = declare("min_speech_ms", int64_t{250},
      "Shortest speech transcribed, in milliseconds", "").as_int();
  const int64_t speech_pad_ms = declare("speech_pad_ms", int64_t{200},
      "Audio included before and after speech, in milliseconds", "").as_int();
  const double max_segment_s = declare("max_segment_s", 25.0,
      "Longest speech transcribed at once, in seconds",
      "Longer speech is transcribed in pieces. Whisper takes at most 30 s.").as_double();
  const double partial_interval_s = declare("partial_interval_s", 0.0,
      "How often to report speech still going on as a partial result, in seconds",
      "0 for only final results. Each partial result transcribes the speech so far.").as_double();
  const double no_speech_threshold = declare("no_speech_threshold", 0.6,
      "Text whisper thinks is not speech, with at least this probability, is dropped",
      "From 0 to 1.").as_double();

  if (vad_threshold <= 0.0 || vad_threshold >= 1.0 || threads < 1 || min_silence_ms <= 0 ||
    min_speech_ms < 0 || speech_pad_ms < 0 || max_segment_s <= 1.0 || max_segment_s > 30.0 ||
    partial_interval_s < 0.0 || gpu_device < 0 || gpu_device > INT_MAX)
  {
    return std::string("invalid whisper parameters: vad_threshold must be between 0 and 1, "
             "threads at least 1, min_silence_ms positive, max_segment_s from 1 to 30, and the "
             "others, such as gpu_device, not negative");
  }

  WhisperSettings settings;
  std::string error;
  ModelSearch search;
  search.cache_dir = cache_dir;
  search.download = download;
  // Stop a download when the node shuts down
  search.abort = [context = node.get_node_base_interface()->get_context()](std::uint64_t) {
      return !context->is_valid();
    };
  auto model_path = audio2_whisper_stt::find_model(model, search, error);
  if (!model_path) {
    return error;
  }
  auto vad_path = audio2_whisper_stt::find_model(
    vad_model.empty() ? DEFAULT_VAD_MODEL : vad_model, search, error);
  if (!vad_path) {
    return error;
  }
  settings.model_path = *model_path;
  settings.model_name = model;
  settings.vad_model_path = *vad_path;
  settings.threads = static_cast<int>(threads);
  settings.use_gpu = use_gpu;
  settings.gpu_device = static_cast<int>(gpu_device);
  settings.flash_attn = flash_attn;
  settings.no_speech_threshold = static_cast<float>(no_speech_threshold);
  auto samples = [](double seconds) {return static_cast<int64_t>(seconds * SAMPLERATE);};
  settings.segmenter.window = VAD_WINDOW;
  settings.segmenter.threshold = static_cast<float>(vad_threshold);
  settings.segmenter.min_silence = samples(min_silence_ms / 1000.0);
  settings.segmenter.min_speech = samples(min_speech_ms / 1000.0);
  settings.segmenter.pad = samples(speech_pad_ms / 1000.0);
  settings.segmenter.max_speech = samples(max_segment_s) - 2 * settings.segmenter.pad;
  settings.segmenter.partial_interval = samples(partial_interval_s);
  return load(settings);
}

std::optional<std::string> WhisperSttEngine::load(const WhisperSettings & settings)
{
  route_whisper_log();
  settings_ = settings;
  RCLCPP_INFO(engine_logger(), "Loading whisper model %s", settings.model_path.c_str());
  whisper_context_params context_params = whisper_context_default_params();
  context_params.use_gpu = settings.use_gpu;
  context_params.gpu_device = settings.gpu_device;
  context_params.flash_attn = settings.flash_attn;
  context_ = whisper_init_from_file_with_params(settings.model_path.c_str(), context_params);
  if (!context_) {
    return "cannot load whisper model " + settings.model_path;
  }
  whisper_vad_context_params vad_params = whisper_vad_default_context_params();
  vad_params.n_threads = 1;
  vad_params.use_gpu = false;
  vad_ = whisper_vad_init_from_file_with_params(settings.vad_model_path.c_str(), vad_params);
  if (!vad_) {
    whisper_free(context_);
    context_ = nullptr;
    return "cannot load voice activity detection model " + settings.vad_model_path;
  }
  return std::nullopt;
}

std::unique_ptr<audio2_stream::SttSession> WhisperSttEngine::start(
  const audio2_stream::SttParams & params,
  const ResultCallback & on_result,
  const std::atomic<bool> & stop,
  std::string & error)
{
  if (!context_ || !vad_) {
    error = "the whisper engine is not initialized";
    return nullptr;
  }
  if (!params.model.empty() && params.model != settings_.model_name) {
    RCLCPP_WARN(engine_logger(), "Using whisper model %s, not %s: the model is chosen when the "
      "engine starts, by the whisper.model or stt_model parameter",
      settings_.model_name.c_str(), params.model.c_str());
  }
  std::string language = params.language;
  if (language.empty()) {
    // English-only models know only English; others work out the language
    language = whisper_is_multilingual(context_) ? "auto" : "en";
  } else if (language != "auto" && whisper_lang_id(language.c_str()) < 0) {
    error = "whisper does not know language " + language;
    return nullptr;
  } else if (language != "en" && !whisper_is_multilingual(context_)) {
    error = "whisper model " + settings_.model_name + " is English only, so cannot transcribe " +
      language + ": choose a multilingual model, such as base";
    return nullptr;
  }
  return std::make_unique<Session>(*this, language, params.prompt, on_result, stop);
}

}  // namespace audio2_whisper_stt
