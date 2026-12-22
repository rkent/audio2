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

#ifndef LIB__ROSTRANSPORT_HPP_
#define LIB__ROSTRANSPORT_HPP_

// Internal to the audio2_stream library; not installed. The built-in audio transport "ros":
// AudioChunk messages on topics.

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// Endpoints are topic names, resolved by the node, so remapping applies. Chunks are published
// and subscribed to with the QoS of the node's chunk_qos_reliability and chunk_qos_depth
// parameters, and written in the encoding of its chunk_encoding parameter; each is declared,
// if the node has not declared it, when first needed. Callbacks come from the node's executor.
// The node given to initialize() must outlive the transport.
class AUDIO2_STREAM_PUBLIC RosTransport : public AudioTransport
{
public:
  using AudioChunk = audio2_stream_msgs::msg::AudioChunk;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::optional<std::string> open_writer(
    const std::string & endpoint,
    std::unique_ptr<ChunkWriter> & writer) override;
  std::optional<std::string> listen(
    const std::string & endpoint, ChunkCallback on_chunk,
    std::unique_ptr<ChunkListener> & listener) override;
  bool calls_from_executor() const override {return true;}

private:
  rclcpp::Node * node_ = nullptr;
  rclcpp::QoS qos_{1};
  std::mutex mutex_;
  // Set on the first writer
  std::optional<ChunkEncoding> encoding_;
  // One publisher per topic, kept for later streams, which then need no discovery
  std::map<std::string, rclcpp::Publisher<AudioChunk>::SharedPtr> publishers_;
};

}  // namespace audio2_stream

#endif  // LIB__ROSTRANSPORT_HPP_
