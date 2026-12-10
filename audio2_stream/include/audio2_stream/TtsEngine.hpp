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

#ifndef AUDIO2_STREAM__TTSENGINE_HPP_
#define AUDIO2_STREAM__TTSENGINE_HPP_

// Interface for text-to-speech engines used by audio2_play_node.
//
// An engine is selected by the provider name of a TtsRequest. Engines in other packages are
// pluginlib classes derived from audio2_stream::TtsEngine, exported with a plugin description
// file (pluginlib_export_plugin_description_file(audio2_stream plugins.xml)). The class's lookup
// name in that file (the "name" attribute) is the provider name, and may contain only letters,
// digits, '-' and '_'. Plugin packages link to audio2_stream::tts_engine, which provides this
// header and rclcpp.
//
// The node creates one instance of each engine when it starts and keeps it until it exits.

#include <atomic>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// Sample format of an engine's audio. Samples are native-endian and interleaved by channel.
enum class TtsSampleFormat
{
  S16,  // 16-bit signed integer
  S32,  // 32-bit signed integer
  F32,  // 32-bit float, nominally -1.0 to 1.0
};

struct TtsAudioFormat
{
  // Must be a rate the stream supports: 8000, 16000, 22050, 24000, 32000, 44100, 48000,
  // 96000 or 192000
  int samplerate = 0;
  // 1 or 2
  int channels = 1;
  TtsSampleFormat sample_format = TtsSampleFormat::S16;
};

// One request, from TtsRequest. Fields other than text may be empty; their meaning is up to
// the engine.
struct TtsParams
{
  std::string text;
  std::string voice;
  std::string model;
  std::string format;
};

class TtsEngine
{
public:
  virtual ~TtsEngine() = default;

  // Called by the engine to report its audio format, before any audio. Returns false when the
  // engine should stop, for example because the stream cannot play that format.
  using FormatCallback = std::function<bool (const TtsAudioFormat & format)>;
  // Called with audio as it is produced: frames frames in the reported format. Returns false
  // when the engine should stop, because the request was cancelled or the audio could not be
  // used.
  using AudioCallback = std::function<bool (const void * data, std::size_t frames)>;

  // Prepare the engine, for example by loading models. Called once, on first use (or at
  // startup if the engine is preloaded), from a thread other than the node's executor.
  // name is the provider name the engine was loaded as; parameters an engine declares on node
  // should start with it. Keep the constructor cheap: every installed engine is constructed
  // when the node starts. Returns an error message on failure; initialization is then
  // retried on a later request.
  virtual std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) = 0;

  // Synthesize params.text. Blocks until the audio has been delivered, or until stop is set
  // (the stream is shutting down), and should return promptly once it is. Calls on_format
  // once, before any call to on_audio. Unless thread_safe() is true, calls are serialized:
  // there is never more than one synthesize() running on an engine. Returns an error message
  // on failure.
  virtual std::optional<std::string> synthesize(
    const TtsParams & params,
    const FormatCallback & on_format,
    const AudioCallback & on_audio,
    const std::atomic<bool> & stop) = 0;

  // True if synthesize() may run for several requests at once
  virtual bool thread_safe() const {return false;}

  // Voices the engine offers, if it can list them
  virtual std::vector<std::string> voices() const {return {};}

  // Called, possibly from another thread and at any time (including before initialize() or
  // while no request is running), after a stop flag passed to synthesize() has been set. An
  // engine whose synthesize() waits without checking stop regularly should wake up and
  // check it.
  virtual void wake() {}
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__TTSENGINE_HPP_
