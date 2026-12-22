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

#include "RosTransport.hpp"

#include <exception>
#include <utility>

#include "audio2_stream/chunk_qos.hpp"

namespace audio2_stream
{

namespace
{

class RosWriter : public ChunkWriter
{
public:
  RosWriter(
    rclcpp::Publisher<RosTransport::AudioChunk>::SharedPtr publisher,
    ChunkEncoding encoding)
  : publisher_(std::move(publisher)), encoding_(encoding) {}

  std::optional<std::string> write(const ChunkEvent & chunk) override
  {
    auto message = std::make_unique<RosTransport::AudioChunk>();
    message->header.stamp = chunk.stamp;
    message->header.frame_id = chunk.frame_id;
    auto & header = message->stream;
    header.uuid.uuid = chunk.stream_id;
    header.handle = chunk.handle;
    header.description = chunk.description;
    header.volume = 1.0f;
    if (chunk.end) {
      header.sequence = header.SEQUENCE_EOS;
    } else {
      header.sequence = chunk.sequence;
      const auto & audio = chunk.audio;
      if (auto err = encode_chunk_audio(audio.samples.data(), audio.frames(), audio.channels,
          audio.samplerate, encoding_, *message))
      {
        return "cannot encode the audio: " + *err;
      }
    }
    publisher_->publish(std::move(message));
    return std::nullopt;
  }

private:
  rclcpp::Publisher<RosTransport::AudioChunk>::SharedPtr publisher_;
  ChunkEncoding encoding_;
};

class RosListener : public ChunkListener
{
public:
  explicit RosListener(rclcpp::Subscription<RosTransport::AudioChunk>::SharedPtr subscription)
  : subscription_(std::move(subscription)) {}

private:
  rclcpp::Subscription<RosTransport::AudioChunk>::SharedPtr subscription_;
};

}  // namespace

std::optional<std::string> RosTransport::initialize(rclcpp::Node & node, const std::string &)
{
  node_ = &node;
  try {
    if (node.has_parameter("chunk_qos_reliability") && node.has_parameter("chunk_qos_depth")) {
      std::string error;
      auto qos = make_chunk_qos(node.get_parameter("chunk_qos_reliability").as_string(),
          node.get_parameter("chunk_qos_depth").as_int(), error);
      if (!qos) {
        return error;
      }
      qos_ = *qos;
    } else {
      qos_ = declare_chunk_qos_parameters(node);
    }
  } catch (const std::exception & e) {
    return std::string(e.what());
  }
  return std::nullopt;
}

std::optional<std::string> RosTransport::open_writer(
  const std::string & endpoint,
  std::unique_ptr<ChunkWriter> & writer)
{
  if (!node_) {
    return std::string("the transport is not initialized");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    if (!encoding_) {
      if (node_->has_parameter("chunk_encoding")) {
        const std::string name = node_->get_parameter("chunk_encoding").as_string();
        encoding_ = parse_chunk_encoding(name);
        if (!encoding_) {
          return "unknown chunk_encoding \"" + name + "\"";
        }
      } else {
        encoding_ = declare_chunk_encoding_parameter(*node_);
      }
    }
    auto & publisher = publishers_[endpoint];
    if (!publisher) {
      publisher = node_->create_publisher<AudioChunk>(endpoint, qos_);
    }
    writer = std::make_unique<RosWriter>(publisher, *encoding_);
  } catch (const std::exception & e) {
    publishers_.erase(endpoint);
    return "cannot publish to topic " + endpoint + ": " + e.what();
  }
  return std::nullopt;
}

std::optional<std::string> RosTransport::listen(
  const std::string & endpoint, ChunkCallback on_chunk,
  std::unique_ptr<ChunkListener> & listener)
{
  if (!node_) {
    return std::string("the transport is not initialized");
  }
  if (!on_chunk) {
    return std::string("no callback");
  }
  try {
    auto logger = node_->get_logger();
    auto subscription = node_->create_subscription<AudioChunk>(endpoint, qos_,
        [on_chunk = std::move(on_chunk), logger](const AudioChunk::SharedPtr message) {
          ChunkEvent chunk;
          if (auto err = decode_chunk(*message, chunk)) {
            static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
            RCLCPP_ERROR_THROTTLE(logger, throttle_clock, 1000,
              "Cannot decode audio chunk %u of <%s>: %s", message->stream.sequence,
              message->stream.description.c_str(), err->c_str());
            return;
          }
          on_chunk(std::move(chunk));
        });
    listener = std::make_unique<RosListener>(std::move(subscription));
  } catch (const std::exception & e) {
    return "cannot subscribe to topic " + endpoint + ": " + e.what();
  }
  return std::nullopt;
}

}  // namespace audio2_stream
