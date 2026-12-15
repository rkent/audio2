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

#ifndef WHISPERSTTENGINE_HPP_
#define WHISPERSTTENGINE_HPP_

// Speech-to-text with whisper.cpp: provider "whisper" of audio2_stt_node. Internal to
// audio2_whisper_stt; not installed.

#include <atomic>
#include <memory>
#include <optional>
#include <string>

#include "audio2_stream/SttEngine.hpp"
#include "audio2_stream/SpeechSegmenter.hpp"

struct whisper_context;
struct whisper_vad_context;

namespace audio2_whisper_stt
{

using audio2_stream::SegmenterSettings;
using audio2_stream::SpeechSegment;
using audio2_stream::SpeechSegmenter;

// Send whisper.cpp's log, which is chatty at info level, to ROS loggers, at debug level for its
// information. Called before using whisper.cpp.
void route_whisper_log();

// Settings from the engine's parameters
struct WhisperSettings
{
  // Model file, and the name it was given as
  std::string model_path;
  std::string model_name;
  std::string vad_model_path;
  int threads = 4;
  bool use_gpu = false;
  // With use_gpu: the GPU to use, and whether to use flash attention
  int gpu_device = 0;
  bool flash_attn = true;
  // Segments whisper thinks are not speech, with at least this probability, are dropped
  float no_speech_threshold = 0.6f;
  SegmenterSettings segmenter;
};

// Finds speech in each stream with the Silero voice activity detector of whisper.cpp, as audio
// arrives, and transcribes each piece of speech with Whisper once it ends (or, with
// partial_interval_s, as it goes on).
//
// One model is shared by all sessions, so sessions run one at a time (thread_safe() is false).
class WhisperSttEngine : public audio2_stream::SttEngine
{
public:
  static constexpr int SAMPLERATE = 16000;
  // Samples in each window of the voice activity detector, at SAMPLERATE
  static constexpr int VAD_WINDOW = 512;

  WhisperSttEngine() = default;
  ~WhisperSttEngine() override;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  audio2_stream::SttInputFormat input_format() const override {return {SAMPLERATE, 1};}
  std::unique_ptr<audio2_stream::SttSession> start(
    const audio2_stream::SttParams & params,
    const ResultCallback & on_result,
    const std::atomic<bool> & stop,
    std::string & error) override;

  // Load the models given by settings, without a node (for tests)
  std::optional<std::string> load(const WhisperSettings & settings);

  // The file of a model: name as is if it is a path (has a '/' or ends in .bin), else
  // ggml-NAME.bin among the models whisper_cpp_vendor installs, without downloading it (see
  // audio2_whisper_stt::find_model in ModelStore.hpp). Returns nullopt, with the reason in
  // error, if there is no such file.
  static std::optional<std::string> find_model(const std::string & name, std::string & error);

private:
  class Session;

  WhisperSettings settings_;
  whisper_context * context_ = nullptr;
  whisper_vad_context * vad_ = nullptr;
};

}  // namespace audio2_whisper_stt

#endif  // WHISPERSTTENGINE_HPP_
