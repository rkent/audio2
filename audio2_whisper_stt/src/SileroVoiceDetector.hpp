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

#ifndef SILEROVOICEDETECTOR_HPP_
#define SILEROVOICEDETECTOR_HPP_

// The Silero voice activity detector of whisper.cpp, as voice activity detector plugin "silero"
// of audio2_stream (VoiceDetector.hpp), for engines such as the HTTP template engines. Internal
// to audio2_whisper_stt; not installed.

#include <cstddef>
#include <memory>
#include <optional>
#include <string>

#include "audio2_stream/VoiceDetector.hpp"

namespace audio2_whisper_stt
{

// Each session loads its own copy of the model (2 MB), so sessions can run at once
class SileroVoiceDetector : public audio2_stream::VoiceDetector
{
public:
  // Samples in each window, at SAMPLERATE
  static constexpr std::size_t WINDOW = 512;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::size_t window() const override {return WINDOW;}
  std::unique_ptr<audio2_stream::VoiceDetectorSession> start(std::string & error) override;

  // Use the model file at path, without a node (for tests)
  std::optional<std::string> load(const std::string & path);

private:
  std::string model_path_;
};

}  // namespace audio2_whisper_stt

#endif  // SILEROVOICEDETECTOR_HPP_
