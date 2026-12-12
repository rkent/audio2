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

#include "SherpaTtsEngine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <thread>
#include <utility>

#include "OnnxRuntime.hpp"
#include "sherpa-onnx/c-api/cxx-api.h"

namespace audio2_sherpa_stt
{

namespace sherpa = sherpa_onnx::cxx;

namespace
{

const rclcpp::Logger & engine_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_sherpa_stt.tts");
  return logger;
}

std::string path_of(const ModelPaths & paths, const std::string & role)
{
  auto found = paths.find(role);
  return found == paths.end() ? std::string() : found->second;
}

std::string join(const std::vector<std::string> & names)
{
  std::string text;
  for (const auto & name : names) {
    text += (text.empty() ? "" : ", ") + name;
  }
  return text;
}

// Raise a quiet recording to about -20 dBFS RMS, without clipping: Pocket TTS speaks about as
// loudly as the recording it is given, and some (such as marius) are quiet. Kyutai likewise
// normalizes the loudness of the voices it makes embeddings of. Never made quieter.
void raise_quiet(std::vector<float> & samples)
{
  double sum = 0.0;
  float peak = 0.0f;
  for (float s : samples) {
    sum += static_cast<double>(s) * s;
    peak = std::max(peak, std::abs(s));
  }
  if (samples.empty() || peak <= 0.0f) {
    return;
  }
  constexpr double TARGET_RMS = 0.1;  // -20 dBFS
  const double rms = std::sqrt(sum / static_cast<double>(samples.size()));
  const double gain = std::min(TARGET_RMS / rms, 0.99 / peak);
  if (gain > 1.0) {
    for (float & s : samples) {
      s = static_cast<float>(s * gain);
    }
  }
}

// What synthesize() passes to sherpa-onnx's callback
struct Delivery
{
  const audio2_stream::TtsEngine::AudioCallback * on_audio = nullptr;
  const std::atomic<bool> * stop = nullptr;
  std::size_t frames = 0;
  bool refused = false;
};

// Called by sherpa-onnx with each piece of audio as it is made; 0 stops it
int32_t deliver(const float * samples, int32_t count, float /*progress*/, void * arg)
{
  auto & delivery = *static_cast<Delivery *>(arg);
  if (delivery.stop->load()) {
    return 0;
  }
  if (count > 0) {
    if (!(*delivery.on_audio)(samples, static_cast<std::size_t>(count))) {
      delivery.refused = true;
      return 0;
    }
    delivery.frames += static_cast<std::size_t>(count);
  }
  return 1;
}

}  // namespace

SherpaTtsEngine::SherpaTtsEngine() = default;
SherpaTtsEngine::~SherpaTtsEngine() = default;

std::optional<std::string> SherpaTtsEngine::initialize(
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

  const std::string model = declare("model", std::string(DEFAULT_TTS_MODEL),
      "Speech synthesis model: a name from the model catalog", "").as_string();
  const std::string models_file = declare("models_file", std::string(),
      "A model catalog of your own, whose models are added to those of sherpa_onnx_vendor",
      "In the format of sherpa_onnx_vendor's models.txt. Empty for none.").as_string();
  const std::string voice = declare("voice", std::string(),
      "Voice used unless a request asks for another: one of the model's voices, or the path of "
      "a recording (WAV, mono) to speak like",
      "Empty for the model's first voice (alba, for pocket-tts-en).").as_string();
  const bool download = declare("download", true,
      "Download models that are not installed when they are first used",
      "Into cache_dir, from the pinned sources of the model catalog.").as_bool();
  const std::string cache_dir = declare("cache_dir", std::string(DEFAULT_CACHE_DIR),
      "Folder of downloaded models, also searched for models",
      "Relative to the node's working directory, unless absolute.").as_string();
  const auto default_threads = static_cast<int64_t>(
    std::clamp(std::thread::hardware_concurrency(), 1u, 2u));
  const int64_t threads = declare("threads", default_threads,
      "Threads used to synthesize speech", "").as_int();
  const std::string provider = declare("provider", std::string("cpu"),
      "ONNX Runtime execution provider",
      "cpu, or cuda if sherpa_onnx_vendor was built with SHERPA_ONNX_VENDOR_GPU.").as_string();
  const int64_t steps = declare("steps", int64_t{5},
      "Flow-matching steps for each piece of audio",
      "At least 1; more is slower, and may sound better.").as_int();
  if (threads < 1 || steps < 1) {
    return std::string("invalid sherpa parameters: threads and steps must be at least 1");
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
  if (!info || !info->is_tts()) {
    return "there is no sherpa speech synthesis model " + model + ". The models are " +
           catalog->names(true) + " (sherpa_onnx_vendor's models.txt" +
           (models_file.empty() ? std::string(")") : ", and " + models_file + ")");
  }

  ModelSearch search;
  search.cache_dir = cache_dir;
  search.download = download;
  // Stop a download when the node shuts down
  search.abort = [context = node.get_node_base_interface()->get_context()](std::uint64_t) {
      return !context->is_valid();
    };
  SherpaTtsSettings settings;
  settings.model = *info;
  auto paths = find_model(*info, search, error);
  if (!paths) {
    return error;
  }
  settings.paths = *paths;
  settings.voice = voice;
  settings.threads = static_cast<int>(threads);
  settings.provider = provider;
  settings.steps = static_cast<int>(steps);
  return load(settings);
}

std::optional<std::string> SherpaTtsEngine::load(const SherpaTtsSettings & settings)
{
  if (auto problem = check_model(settings.model)) {
    return problem;
  }
  if (settings.model.kind != "tts-pocket") {
    return "model " + settings.model.name + " is not a speech synthesis model";
  }
  if (settings.voice.empty() && settings.model.voices().empty()) {
    return "model " + settings.model.name + " has no voices: give the path of a recording to "
           "speak like as the voice";
  }
  // Before the first call into sherpa-onnx
  if (auto problem = prepare_onnxruntime()) {
    return problem;
  }
  tts_.reset();
  {
    std::lock_guard<std::mutex> lock(references_mutex_);
    references_.clear();
  }
  settings_ = settings;
  auto path = [&settings](const char * role) {return path_of(settings.paths, role);};
  RCLCPP_INFO(engine_logger(), "Loading sherpa-onnx model %s (%s)",
    settings.model.name.c_str(), settings.model.kind.c_str());

  sherpa::OfflineTtsConfig config;
  config.model.pocket.lm_flow = path("lm_flow");
  config.model.pocket.lm_main = path("lm_main");
  config.model.pocket.encoder = path("encoder");
  config.model.pocket.decoder = path("decoder");
  config.model.pocket.text_conditioner = path("text_conditioner");
  config.model.pocket.vocab_json = path("vocab_json");
  config.model.pocket.token_scores_json = path("token_scores_json");
  config.model.num_threads = settings.threads;
  config.model.provider = provider_with_options(settings.provider);
  auto tts = std::make_unique<sherpa::OfflineTts>(sherpa::OfflineTts::Create(config));
  if (!tts->Get()) {
    return "sherpa-onnx cannot load model " + settings.model.name + " (" +
           settings.model.kind + "); its messages are in the node's output";
  }
  tts_ = std::move(tts);

  // The voice used by default must be there
  const std::string voice = settings.voice.empty() ? settings.model.voices().front() :
    settings.voice;
  const Reference * reference = nullptr;
  if (auto problem = reference_of(voice, reference)) {
    tts_.reset();
    return problem;
  }
  RCLCPP_INFO(engine_logger(), "Loaded sherpa-onnx model %s: %d Hz, voice %s",
    settings.model.name.c_str(), tts_->SampleRate(), voice.c_str());
  return std::nullopt;
}

std::optional<std::string> SherpaTtsEngine::reference_of(
  const std::string & voice, const Reference * & reference)
{
  std::string path = path_of(settings_.paths, VOICE_ROLE_PREFIX + voice);
  if (path.empty()) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(voice, ec)) {
      const auto names = settings_.model.voices();
      return "there is no sherpa voice " + voice + ": give one of the voices of model " +
             settings_.model.name + " (" + (names.empty() ? "none" : join(names)) +
             "), or the path of a recording (WAV) to speak like";
    }
    path = voice;
  }
  std::lock_guard<std::mutex> lock(references_mutex_);
  auto found = references_.find(path);
  if (found == references_.end()) {
    sherpa::Wave wave = sherpa::ReadWave(path);
    if (wave.samples.empty() || wave.sample_rate <= 0) {
      return "cannot read the recording " + path + " of voice " + voice +
             ": it must be a mono WAV file";
    }
    raise_quiet(wave.samples);
    found = references_.emplace(path, Reference{std::move(wave.samples), wave.sample_rate}).first;
  }
  reference = &found->second;
  return std::nullopt;
}

std::optional<std::string> SherpaTtsEngine::synthesize(
  const audio2_stream::TtsParams & params,
  const FormatCallback & on_format,
  const AudioCallback & on_audio,
  const std::atomic<bool> & stop)
{
  if (!tts_) {
    return std::string("the sherpa engine has no model loaded");
  }
  if (!params.model.empty() && params.model != settings_.model.name) {
    return "the sherpa engine speaks with model " + settings_.model.name + ", not " +
           params.model + ": set its model parameter to change it";
  }
  const std::string voice = !params.voice.empty() ? params.voice :
    !settings_.voice.empty() ? settings_.voice : settings_.model.voices().front();
  const Reference * reference = nullptr;
  if (auto problem = reference_of(voice, reference)) {
    return problem;
  }

  audio2_stream::TtsAudioFormat format;
  format.samplerate = tts_->SampleRate();
  format.channels = 1;
  format.sample_format = audio2_stream::TtsSampleFormat::F32;
  if (!on_format(format)) {
    return std::nullopt;
  }

  sherpa::GenerationConfig generation;
  generation.reference_audio = reference->samples;
  generation.reference_sample_rate = reference->samplerate;
  generation.num_steps = settings_.steps;
  Delivery delivery;
  delivery.on_audio = &on_audio;
  delivery.stop = &stop;
  // The audio is delivered as it is made. sherpa-onnx shortens long pauses (silence_scale) only
  // in the whole it returns at the end, so they stay as the model made them.
  const sherpa::GeneratedAudio audio = tts_->Generate(params.text, generation, deliver,
      &delivery);
  if (delivery.refused || stop.load()) {
    return std::nullopt;
  }
  // The callback gives every piece of the audio; this is in case it did not
  if (delivery.frames == 0 && !audio.samples.empty()) {
    on_audio(audio.samples.data(), audio.samples.size());
    delivery.frames = audio.samples.size();
  }
  if (delivery.frames == 0) {
    return "sherpa-onnx produced no audio for \"" + params.text + "\"";
  }
  return std::nullopt;
}

std::vector<std::string> SherpaTtsEngine::voices() const
{
  return settings_.model.voices();
}

}  // namespace audio2_sherpa_stt
