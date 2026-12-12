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

#ifndef SHERPASTTENGINE_HPP_
#define SHERPASTTENGINE_HPP_

// Speech-to-text with sherpa-onnx: provider "sherpa" of audio2_stt_node. Internal to
// audio2_sherpa_stt; not installed.

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/SttEngine.hpp"
#include "ModelCatalog.hpp"

namespace sherpa_onnx::cxx
{
class OnlineRecognizer;
class OfflineRecognizer;
}  // namespace sherpa_onnx::cxx

namespace audio2_sherpa_stt
{

// Settings from the engine's parameters
struct SherpaSettings
{
  // The speech recognition model, and its files
  ModelInfo model;
  ModelPaths paths;
  // The files of the voice activity detector, for offline models
  ModelPaths vad_paths;
  int threads = 2;
  // ONNX Runtime execution provider: cpu, or cuda if sherpa_onnx_vendor was built for it
  std::string provider = "cpu";
  // greedy_search, or modified_beam_search for transducers
  std::string decoding_method = "greedy_search";
  // Phrases recognition is biased towards (contextual biasing), each optionally followed by
  // " :SCORE" for its own boost; empty for none. Only for streaming transducer models with a
  // bpe_vocab in the catalog, and they switch decoding_method to modified_beam_search.
  std::vector<std::string> hotwords;
  // How much the hotwords are boosted, unless a phrase gives its own score
  float hotwords_score = 1.5f;

  // Voice activity detection, for offline models
  float vad_threshold = 0.5f;
  float min_silence_s = 0.5f;
  float min_speech_s = 0.25f;
  // Speech longer than this is split, by asking for a shorter pause
  float max_speech_s = 20.0f;

  // Endpoints of streaming models: a pause this long after speech ends it, and speech this long
  // is ended at once
  float endpoint_silence_s = 0.8f;
  float max_utterance_s = 20.0f;

  // How often to publish a partial result while speech goes on, in seconds of audio; 0 for none
  double partial_interval_s = 0.0;
};

// The hotwords as sherpa-onnx's hotwords text, into text: a phrase a line, in upper case if the
// model's tokens (tokens_path) are. Empty if there are none. Returns why the model cannot use
// them, or why a hotword is malformed, or nullopt.
std::optional<std::string> hotwords_text(
  const ModelInfo & model, const std::string & tokens_path,
  const std::vector<std::string> & hotwords, std::string & text);

// Recognizes speech with sherpa-onnx. Streaming (online) models take the audio as it comes,
// and say themselves where each utterance ends. Offline models transcribe whole utterances,
// which the Silero voice activity detector finds as audio arrives.
//
// One model is shared by all sessions, so sessions run one at a time (thread_safe() is false).
class SherpaSttEngine : public audio2_stream::SttEngine
{
public:
  static constexpr int SAMPLERATE = 16000;
  // Samples in each window of the voice activity detector, at SAMPLERATE
  static constexpr int VAD_WINDOW = 512;

  SherpaSttEngine();
  ~SherpaSttEngine() override;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  audio2_stream::SttInputFormat input_format() const override {return {SAMPLERATE, 1};}
  std::unique_ptr<audio2_stream::SttSession> start(
    const audio2_stream::SttParams & params,
    const ResultCallback & on_result,
    const std::atomic<bool> & stop,
    std::string & error) override;

  // Load the model given by settings, without a node (for tests)
  std::optional<std::string> load(const SherpaSettings & settings);

  const SherpaSettings & settings() const {return settings_;}

private:
  class OnlineSession;
  class OfflineSession;

  SherpaSettings settings_;
  std::unique_ptr<sherpa_onnx::cxx::OnlineRecognizer> online_;
  std::unique_ptr<sherpa_onnx::cxx::OfflineRecognizer> offline_;
};

}  // namespace audio2_sherpa_stt

#endif  // SHERPASTTENGINE_HPP_
