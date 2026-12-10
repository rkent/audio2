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

#include "SileroVoiceDetector.hpp"

#include <whisper.h>

#include <filesystem>
#include <utility>
#include <vector>

#include "ModelStore.hpp"
#include "WhisperSttEngine.hpp"

namespace audio2_whisper_stt
{

namespace
{

class SileroSession : public audio2_stream::VoiceDetectorSession
{
public:
  // The detector's state starts as it is left: cleared here, as detection without a reset
  // (whisper_vad_detect_speech_no_reset) does not clear it
  explicit SileroSession(whisper_vad_context * context)
  : context_(context)
  {
    whisper_vad_reset_state(context_);
  }

  ~SileroSession() override
  {
    whisper_vad_free(context_);
  }

  SileroSession(const SileroSession &) = delete;
  SileroSession & operator=(const SileroSession &) = delete;

  std::optional<std::string> detect(
    const float * samples, std::size_t frames, std::vector<float> & probabilities) override
  {
    const std::size_t windows = frames / SileroVoiceDetector::WINDOW;
    if (windows == 0) {
      return std::nullopt;
    }
    if (!whisper_vad_detect_speech_no_reset(context_, samples,
      static_cast<int>(windows * SileroVoiceDetector::WINDOW)))
    {
      return std::string("Silero failed");
    }
    if (whisper_vad_n_probs(context_) != static_cast<int>(windows)) {
      return std::string("Silero gave an unexpected number of results");
    }
    const float * probs = whisper_vad_probs(context_);
    probabilities.insert(probabilities.end(), probs, probs + windows);
    return std::nullopt;
  }

private:
  whisper_vad_context * context_;
};

}  // namespace

std::optional<std::string> SileroVoiceDetector::initialize(
  rclcpp::Node & node, const std::string & name)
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
  const std::string model = declare("model", std::string(),
      "Silero model: a name or the path of a ggml Silero model file",
      "Empty for Silero v6.2.0.").as_string();
  const bool download = declare("download", true,
      "Download the model if it is not installed, when it is first used",
      "Into cache_dir, as the whisper engine's models.").as_bool();
  const std::string cache_dir = declare("cache_dir", std::string(DEFAULT_CACHE_DIR),
      "Folder of downloaded models, also searched for the model",
      "Relative to the node's working directory, unless absolute.").as_string();

  ModelSearch search;
  search.cache_dir = cache_dir;
  search.download = download;
  // Stop a download when the node shuts down
  search.abort = [context = node.get_node_base_interface()->get_context()](std::uint64_t) {
      return !context->is_valid();
    };
  std::string error;
  auto path = find_model(model.empty() ? DEFAULT_VAD_MODEL : model, search, error);
  if (!path) {
    return error;
  }
  return load(*path);
}

std::optional<std::string> SileroVoiceDetector::load(const std::string & path)
{
  std::error_code error;
  if (!std::filesystem::exists(path, error)) {
    return "no Silero model " + path;
  }
  route_whisper_log();
  model_path_ = path;
  // Load it once now, so that a bad model is found at once rather than for each stream
  std::string start_error;
  if (!start(start_error)) {
    model_path_.clear();
    return start_error;
  }
  return std::nullopt;
}

std::unique_ptr<audio2_stream::VoiceDetectorSession> SileroVoiceDetector::start(
  std::string & error)
{
  if (model_path_.empty()) {
    error = "the Silero voice activity detector is not initialized";
    return nullptr;
  }
  whisper_vad_context_params params = whisper_vad_default_context_params();
  params.n_threads = 1;
  params.use_gpu = false;
  whisper_vad_context * context =
    whisper_vad_init_from_file_with_params(model_path_.c_str(), params);
  if (!context) {
    error = "cannot load Silero model " + model_path_;
    return nullptr;
  }
  return std::make_unique<SileroSession>(context);
}

}  // namespace audio2_whisper_stt
