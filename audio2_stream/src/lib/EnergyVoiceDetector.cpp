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

#include "EnergyVoiceDetector.hpp"

#include <algorithm>
#include <cmath>

namespace audio2_stream
{

namespace
{

class EnergySession : public VoiceDetectorSession
{
public:
  explicit EnergySession(double threshold_db)
  : threshold_db_(threshold_db) {}

  std::optional<std::string> detect(
    const float * samples, std::size_t frames, std::vector<float> & probabilities) override
  {
    for (std::size_t at = 0; at + EnergyVoiceDetector::WINDOW <= frames;
      at += EnergyVoiceDetector::WINDOW)
    {
      probabilities.push_back(EnergyVoiceDetector::probability(samples + at,
        EnergyVoiceDetector::WINDOW, threshold_db_));
    }
    return std::nullopt;
  }

private:
  double threshold_db_;
};

}  // namespace

std::optional<std::string> EnergyVoiceDetector::initialize(
  rclcpp::Node & node, const std::string & name)
{
  const std::string parameter = name + ".threshold_db";
  if (!node.has_parameter(parameter)) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = "Level above which audio is taken as speech, in dBFS";
    desc.additional_constraints = "Speech goes on until the level falls 3 dB below it.";
    desc.read_only = true;
    node.declare_parameter(parameter, threshold_db_, desc);
  }
  threshold_db_ = node.get_parameter(parameter).as_double();
  if (threshold_db_ >= 0.0) {
    return std::string(parameter + " must be below 0 dBFS");
  }
  return std::nullopt;
}

std::unique_ptr<VoiceDetectorSession> EnergyVoiceDetector::start(std::string &)
{
  return std::make_unique<EnergySession>(threshold_db_);
}

float EnergyVoiceDetector::probability(
  const float * samples, std::size_t count, double threshold_db)
{
  double sum_squares = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    sum_squares += static_cast<double>(samples[i]) * samples[i];
  }
  const double rms = count > 0 ? std::sqrt(sum_squares / static_cast<double>(count)) : 0.0;
  const double db = 20.0 * std::log10(std::max(rms, 1e-10));
  return static_cast<float>(std::clamp(0.5 + (db - threshold_db) / 20.0, 0.0, 1.0));
}

}  // namespace audio2_stream
