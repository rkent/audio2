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

#ifndef SHERPATTSENGINE_HPP_
#define SHERPATTSENGINE_HPP_

// Speech synthesis with sherpa-onnx: provider "sherpa" of audio2_play_node. Internal to
// audio2_sherpa_stt; not installed.

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/TtsEngine.hpp"
#include "ModelCatalog.hpp"

namespace sherpa_onnx::cxx
{
class OfflineTts;
}  // namespace sherpa_onnx::cxx

namespace audio2_sherpa_stt
{

// Settings from the engine's parameters
struct SherpaTtsSettings
{
  // The speech synthesis model, and its files (its voices among them)
  ModelInfo model;
  ModelPaths paths;
  // The voice used unless a request asks for another: one of the model's voices, or the path
  // of a recording (WAV) to speak like; empty for the model's first voice
  std::string voice;
  int threads = 2;
  // ONNX Runtime execution provider: cpu, or cuda if sherpa_onnx_vendor was built for it
  std::string provider = "cpu";
  // Flow-matching steps for each piece of audio: more is slower, and may sound better
  int steps = 5;
};

// Speaks with a sherpa-onnx speech synthesis model. Pocket TTS clones the voice of a recording:
// a request's voice is one of the model's voices (voices()), or the path of a WAV file.
//
// One model serves all requests, so they run one at a time (thread_safe() is false).
class SherpaTtsEngine : public audio2_stream::TtsEngine
{
public:
  SherpaTtsEngine();
  ~SherpaTtsEngine() override;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::optional<std::string> synthesize(
    const audio2_stream::TtsParams & params,
    const FormatCallback & on_format,
    const AudioCallback & on_audio,
    const std::atomic<bool> & stop) override;
  std::vector<std::string> voices() const override;

  // Load the model given by settings, without a node (for tests)
  std::optional<std::string> load(const SherpaTtsSettings & settings);

  const SherpaTtsSettings & settings() const {return settings_;}

private:
  // A recording to speak like
  struct Reference
  {
    std::vector<float> samples;
    int samplerate = 0;
  };

  // The recording of a voice: one of the model's voices, or the path of a WAV file. Read once,
  // then kept. Returns an error message, or nullopt with it in reference.
  std::optional<std::string> reference_of(
    const std::string & voice, const Reference * & reference);

  SherpaTtsSettings settings_;
  std::unique_ptr<sherpa_onnx::cxx::OfflineTts> tts_;
  std::mutex references_mutex_;
  std::map<std::string, Reference> references_;
};

}  // namespace audio2_sherpa_stt

#endif  // SHERPATTSENGINE_HPP_
