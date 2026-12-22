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

#ifndef AUDIO2_STREAM__AUDIOTRANSPORTREGISTRY_HPP_
#define AUDIO2_STREAM__AUDIOTRANSPORTREGISTRY_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// The audio transports installed, by name: the built-in "ros", and pluginlib plugins of
// audio2_stream::AudioTransport. Every transport is constructed with the registry; each is
// initialized on first use. Safe to call from several threads.
class AUDIO2_STREAM_PUBLIC AudioTransportRegistry
{
public:
  static constexpr const char * BASE_CLASS = "audio2_stream::AudioTransport";
  // The built-in transport of AudioChunk messages on topics, which a plugin cannot replace
  static constexpr const char * ROS_TRANSPORT = "ros";
  // The transport within one process, a plugin, for tests
  static constexpr const char * MEMORY_TRANSPORT = "memory";
  // Node parameter (a string, read-only) naming the transport a node sends or receives audio
  // chunks with; ROS_TRANSPORT by default
  static constexpr const char * TRANSPORT_PARAMETER = "audio_transport";

  // Declare the node's TRANSPORT_PARAMETER, and return its value
  static std::string declare_transport_parameter(rclcpp::Node & node);

  // Construct the built-in transport and every transport plugin. node must outlive the
  // registry, and any transport it gives.
  explicit AudioTransportRegistry(rclcpp::Node & node);
  // Only the given transports, without pluginlib (for tests)
  AudioTransportRegistry(
    rclcpp::Node & node,
    std::map<std::string, std::shared_ptr<AudioTransport>> transports);

  // The transport of a name, initialized; or nullptr, with why in error, if it is not installed
  // or cannot be initialized (which is retried on the next call). The transport stays usable
  // while the shared_ptr is kept, even after the registry is destroyed.
  std::shared_ptr<AudioTransport> get(const std::string & name, std::string & error);
  // The names of the transports installed, including those that failed to load
  std::vector<std::string> names() const;

private:
  struct Entry
  {
    std::shared_ptr<AudioTransport> transport;
    bool initialized = false;
    // Why the plugin could not be loaded, if it could not
    std::string load_error;
  };

  void add(const std::string & name, std::shared_ptr<AudioTransport> transport);

  rclcpp::Node & node_;
  mutable std::mutex mutex_;
  std::map<std::string, Entry> entries_;  // guarded by mutex_
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__AUDIOTRANSPORTREGISTRY_HPP_
