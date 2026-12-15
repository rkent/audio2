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

#include "audio2_stream/chunk_qos.hpp"

#include <stdexcept>

#include "audio2_stream/config.hpp"

namespace audio2_stream
{

std::optional<rclcpp::QoS> make_chunk_qos(
  const std::string & reliability, int64_t depth, std::string & error)
{
  if (depth < 1) {
    error = "chunk_qos_depth must be at least 1, not " + std::to_string(depth);
    return std::nullopt;
  }
  rclcpp::QoS qos(static_cast<std::size_t>(depth));
  if (reliability == "reliable") {
    qos.reliable();
  } else if (reliability == "best_effort") {
    qos.best_effort();
  } else {
    error = "unknown chunk_qos_reliability \"" + reliability + "\": use one of " +
      CHUNK_QOS_RELIABILITY_NAMES;
    return std::nullopt;
  }
  return qos;
}

rclcpp::QoS declare_chunk_qos_parameters(rclcpp::Node & node)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = "Reliability of the audio chunk topics";
  descriptor.additional_constraints = std::string("One of ") + CHUNK_QOS_RELIABILITY_NAMES +
    ". A reliable subscriber gets nothing from a best_effort publisher.";
  descriptor.read_only = true;
  const std::string reliability = node.declare_parameter<std::string>("chunk_qos_reliability",
      "reliable", descriptor);
  descriptor.description = "Chunks kept for a subscriber that has not yet received them";
  descriptor.additional_constraints = "At least 1.";
  const int64_t depth = node.declare_parameter<int64_t>("chunk_qos_depth", AUDIO_CHUNK_QOS,
      descriptor);
  std::string error;
  auto qos = make_chunk_qos(reliability, depth, error);
  if (!qos) {
    throw std::invalid_argument(error);
  }
  return *qos;
}

}  // namespace audio2_stream
