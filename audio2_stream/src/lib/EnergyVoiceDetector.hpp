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

#ifndef LIB__ENERGYVOICEDETECTOR_HPP_
#define LIB__ENERGYVOICEDETECTOR_HPP_

// Internal to the audio2_stream library; not installed.

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/VoiceDetector.hpp"
#include "audio2_stream/visibility_control.hpp"

namespace audio2_stream
{

// The built-in voice activity detector "energy": any sound loud enough is taken as speech. It
// needs no model, but noise as loud as speech (a fan, a motor, music) is taken as speech too.
//
// The probability of a window is 0.5 at the parameter threshold_db (dBFS, default -40), and
// rises (falls) by 0.1 for each 2 dB above (below) it. So with the segmenter's threshold of
// 0.5, speech starts at threshold_db and ends 3 dB below it.
class AUDIO2_STREAM_PUBLIC EnergyVoiceDetector : public VoiceDetector
{
public:
  static constexpr const char * NAME = "energy";
  // 32 ms, as Silero's
  static constexpr std::size_t WINDOW = 512;
  static constexpr double DEFAULT_THRESHOLD_DB = -40.0;

  explicit EnergyVoiceDetector(double threshold_db = DEFAULT_THRESHOLD_DB)
  : threshold_db_(threshold_db) {}

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::size_t window() const override {return WINDOW;}
  std::unique_ptr<VoiceDetectorSession> start(std::string & error) override;

  // The probability of speech given to a window of count samples
  static float probability(const float * samples, std::size_t count, double threshold_db);

private:
  double threshold_db_;
};

}  // namespace audio2_stream

#endif  // LIB__ENERGYVOICEDETECTOR_HPP_
