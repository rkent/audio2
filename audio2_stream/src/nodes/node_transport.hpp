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

#ifndef NODES__NODE_TRANSPORT_HPP_
#define NODES__NODE_TRANSPORT_HPP_

#include <memory>
#include <stdexcept>
#include <string>

#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/AudioTransportRegistry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// The audio transport the node's audio_transport parameter names, declaring the parameter, and
// initialized. Throws std::invalid_argument, which stops the node, if it is not installed or
// cannot start.
inline std::shared_ptr<AudioTransport> node_transport(rclcpp::Node & node)
{
  const std::string name = AudioTransportRegistry::declare_transport_parameter(node);
  // The transport keeps its plugin's library loaded, so the registry is not needed after this
  AudioTransportRegistry registry(node);
  std::string error;
  auto transport = registry.get(name, error);
  if (!transport) {
    std::string installed;
    for (const auto & installed_name : registry.names()) {
      installed += (installed.empty() ? "" : ", ") + installed_name;
    }
    throw std::invalid_argument(error + " (parameter " +
            AudioTransportRegistry::TRANSPORT_PARAMETER + "; installed: " + installed + ")");
  }
  if (name != AudioTransportRegistry::ROS_TRANSPORT) {
    RCLCPP_INFO(node.get_logger(), "Audio chunks go by the %s transport", name.c_str());
  }
  return transport;
}

}  // namespace audio2_stream

#endif  // NODES__NODE_TRANSPORT_HPP_
