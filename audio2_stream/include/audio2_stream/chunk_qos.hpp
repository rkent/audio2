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

#ifndef AUDIO2_STREAM__CHUNK_QOS_HPP_
#define AUDIO2_STREAM__CHUNK_QOS_HPP_

// The quality of service of AudioChunk topics, which nodes take as parameters.

#include <cstdint>
#include <optional>
#include <string>

#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"

namespace audio2_stream
{

// The names chunk_qos_reliability takes
inline constexpr const char * CHUNK_QOS_RELIABILITY_NAMES = "reliable, best_effort";

// The QoS for reliability ("reliable" or "best_effort") and depth (the chunks kept for a slow
// subscriber, at least 1), or nullopt with the reason in error
AUDIO2_STREAM_PUBLIC
std::optional<rclcpp::QoS> make_chunk_qos(
  const std::string & reliability, int64_t depth, std::string & error);

// Declare a node's read-only chunk_qos_reliability and chunk_qos_depth parameters, for the
// AudioChunk topics it publishes or subscribes to, and return their QoS. Throws
// std::invalid_argument for a value it does not take, which stops the node.
AUDIO2_STREAM_PUBLIC
rclcpp::QoS declare_chunk_qos_parameters(rclcpp::Node & node);

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__CHUNK_QOS_HPP_
