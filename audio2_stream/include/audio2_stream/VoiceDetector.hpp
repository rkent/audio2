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

#ifndef AUDIO2_STREAM__VOICEDETECTOR_HPP_
#define AUDIO2_STREAM__VOICEDETECTOR_HPP_

// Interface for voice activity detectors: they give the probability that each window of audio
// holds speech. Speech-to-text engines that transcribe whole utterances, such as the HTTP
// template engines, use one to find the utterances (with SpeechSegmenter.hpp).
//
// "energy", which judges by the level of the audio, is built into audio2_stream. Others are
// pluginlib classes derived from audio2_stream::VoiceDetector, exported for package
// audio2_stream (pluginlib_export_plugin_description_file(audio2_stream plugins.xml)), as
// engine plugins are; the class's lookup name is the detector's name. audio2_whisper_stt
// provides "silero". Plugin packages link to audio2_stream::stt_engine, which provides this
// header and rclcpp.

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// The detection of one stream. Its calls come from one thread.
class VoiceDetectorSession
{
public:
  virtual ~VoiceDetectorSession() = default;

  // Audio at VoiceDetector::SAMPLERATE, mono, following the previous: a whole number of
  // windows. Appends the probability of speech, from 0 to 1, of each window to probabilities.
  // Returns an error message on failure.
  virtual std::optional<std::string> detect(
    const float * samples, std::size_t frames, std::vector<float> & probabilities) = 0;
};

class VoiceDetector
{
public:
  // The sample rate of the audio detectors take
  static constexpr int SAMPLERATE = 16000;

  virtual ~VoiceDetector() = default;

  // Prepare the detector, for example by loading its model. Called once, from a thread other
  // than the node's executor. name is the name the detector was loaded as; parameters it
  // declares on node should start with it ("name.parameter"), and be declared only if
  // node.has_parameter() is false: several engines may use detectors of the same name. Returns
  // an error message on failure.
  virtual std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) = 0;

  // Samples in each window that has a probability. Called after initialize() succeeds.
  virtual std::size_t window() const = 0;

  // Start detecting speech in one stream. May be called from several threads at once; sessions
  // must not share state that is not thread-safe. Returns nullptr, with an error message in
  // error, on failure.
  virtual std::unique_ptr<VoiceDetectorSession> start(std::string & error) = 0;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__VOICEDETECTOR_HPP_
