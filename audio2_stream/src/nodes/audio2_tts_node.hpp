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

// The audio2_tts_node node, run by the audio2_tts_node executable and loaded as the component
// audio2_stream::TtsNode. It speaks the text of TtsRequests with a text-to-speech engine, as
// audio2_play_node does, but sends the speech as audio chunks through an audio transport rather
// than playing it: to an audio2_play_node on another computer, to several of them, or to any
// other receiver of chunks, such as audio2_stt_node or audio2_record_node.
#ifndef NODES__AUDIO2_TTS_NODE_HPP_
#define NODES__AUDIO2_TTS_NODE_HPP_

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/ChunkSink.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream/logging.hpp"
#include "nodes/node_diagnostics.hpp"
#include "nodes/node_transport.hpp"
#include "nodes/node_tts.hpp"
#include "audio2_stream_msgs/msg/tts_request.hpp"

class Audio2TtsNode : public rclcpp::Node
{
public:
  static inline const rclcpp::Logger rcl_logger = rclcpp::get_logger("audio2_tts");
  // Where the speech goes unless the tts_topic parameter says otherwise: the topic
  // audio2_play_node plays chunks from
  static constexpr const char * DEFAULT_TTS_TOPIC = "play_audio_chunks";

  explicit Audio2TtsNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("audio2_tts_node", options)
  {
        // Parameters
    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Number of frames per audio chunk in the stream";
    param_desc.additional_constraints = "Must be a positive integer.";
    param_desc.read_only = false;
    this->declare_parameter<int>("stream_queue_frames", STREAM_QUEUE_FRAMES, param_desc);

    {
      rcl_interfaces::msg::ParameterDescriptor topic_desc;
      topic_desc.description = "Topic (or, with another audio_transport, endpoint) the speech is "
        "sent to";
      topic_desc.additional_constraints = "Not empty.";
      topic_desc.read_only = true;
      tts_topic_ = this->declare_parameter<std::string>("tts_topic", DEFAULT_TTS_TOPIC,
        topic_desc);
      if (tts_topic_.empty()) {
        throw std::invalid_argument("The tts_topic parameter cannot be empty");
      }
    }
    {
      rcl_interfaces::msg::ParameterDescriptor frame_desc;
      frame_desc.description =
        "Frame for the header.frame_id of the chunks published, such as where they are played";
      frame_desc.additional_constraints = "Empty for none.";
      frame_desc.read_only = true;
      frame_id_ = this->declare_parameter<std::string>("frame_id", "", frame_desc);
    }

    audio2_stream::declare_chunk_encoding_parameter(*this);
    audio2_stream::declare_chunk_qos_parameters(*this);
    transport_ = audio2_stream::node_transport(*this);
        // Open the endpoint now, so that a bad one stops the node, and so that receivers have
        // found it (for ROS, matched its publisher) before the first request: chunks sent
        // before then would be lost
    if (auto err = transport_->open_writer(tts_topic_, idle_writer_)) {
      throw std::invalid_argument("Cannot send speech to " + tts_topic_ + ": " + *err);
    }

    log_frames_callback_ = audio2_stream::logging::declare_log_frames_parameter(*this);

        // Text-to-speech engines, with their parameters
    tts_engines_ = std::make_unique<audio2_stream::NodeTtsEngines>(*this);

        // Subscriber for TtsRequest messages. Not tts_request, which audio2_play_node speaks:
        // with both nodes running, a request there would be both played and sent.
    tts_request_subscriber_ = this->create_subscription<audio2_stream_msgs::msg::TtsRequest>(
            "tts_request_remote", 10,
            std::bind(&Audio2TtsNode::tts_request_callback, this, std::placeholders::_1));

        // Register shutdown callback, removed again when the node is destroyed (as when a
        // component container unloads it)
    shutdown_callback_ = get_node_base_interface()->get_context()->add_on_shutdown_callback(
            std::bind(&Audio2TtsNode::stop_streams_callback, this));

        // Timer to check and clean up finished streams
    timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&Audio2TtsNode::check_streams_callback, this));
    diagnostics_ = std::make_unique<audio2_stream::NodeDiagnostics>(*this,
        [this](std::vector<audio2_stream::NodeDiagnostics::Status> & statuses) {
          fill_diagnostics(statuses);
        });

    RCLCPP_INFO(rcl_logger, "Audio2TtsNode initialized, sending speech to %s",
      tts_topic_.c_str());
  }

  ~Audio2TtsNode() override
  {
    get_node_base_interface()->get_context()->remove_on_shutdown_callback(shutdown_callback_);
    stop_streams_callback();
    idle_writer_.reset();  // Before the transport that made it may go
  }

  void check_streams_callback()
  {
    for (std::size_t i = audio_streams_.size(); i-- > 0; ) {
      auto & stream = audio_streams_[i];
      // A ChunkSink does not complete the shutdown when its stream ends, so finish it here.
      // Its threads have ended or are about to, so this does not wait long.
      if (stream->sink_done() && !stream->finished()) {
        stream->shutdown();
      }
      if (stream->finished()) {
        if (auto error = stream->error()) {
          ++failed_streams_;
          RCLCPP_ERROR(rcl_logger, "%s", error->c_str());
        } else {
          RCLCPP_INFO(rcl_logger, "Sent <%s>", stream->description().c_str());
        }
        audio_streams_.erase(audio_streams_.begin() + static_cast<std::ptrdiff_t>(i));
      }
    }
  }

  // The streams being sent, for /diagnostics
  void fill_diagnostics(std::vector<audio2_stream::NodeDiagnostics::Status> & statuses)
  {
    using audio2_stream::NodeDiagnostics;
    using Status = NodeDiagnostics::Status;
    Status status = NodeDiagnostics::make("text to speech", Status::OK,
        audio_streams_.empty() ? "Idle" : "Sending");
    NodeDiagnostics::add(status, "streams", std::to_string(audio_streams_.size()));
    NodeDiagnostics::add(status, "failed streams", std::to_string(failed_streams_));
    NodeDiagnostics::add(status, "topic", tts_topic_);
    NodeDiagnostics::add(status, "default provider",
      tts_engines_->registry().default_provider());
    statuses.push_back(std::move(status));
  }

  void stop_streams_callback()
  {
    for (auto & stream : audio_streams_) {
      stream->shutdown();
    }
    audio_streams_.clear();
  }

  void tts_request_callback(const audio2_stream_msgs::msg::TtsRequest::SharedPtr msg)
  {
    RCLCPP_INFO(rcl_logger, "Received TtsRequest message, text: %s", msg->text.c_str());

    std::string error;
    auto tts_source = tts_engines_->make_source(msg->text, msg->provider, error);
    if (!tts_source) {
      RCLCPP_ERROR(rcl_logger, "%s", error.c_str());
      return;
    }

        // The writer that sends the speech. A transport may share one connection (for ROS,
        // one publisher) among the writers of an endpoint.
    std::unique_ptr<audio2_stream::ChunkWriter> writer;
    if (auto err = transport_->open_writer(tts_topic_, writer)) {
      RCLCPP_ERROR(rcl_logger, "Cannot send speech to %s: %s", tts_topic_.c_str(), err->c_str());
      return;
    }

        // Each request is a stream of its own, with its own UUID, so requests that overlap are
        // sent at the same time, and the receiver handles them by their handle
    const std::string description = audio2_stream::NodeTtsEngines::description(msg->text);
    audio2_stream::ChunkSink::Options sink_options;
    sink_options.description = description;
    sink_options.handle = msg->handle;
    sink_options.frame_id = frame_id_;
    sink_options.clock = get_clock();
    auto chunk_sink = std::make_unique<audio2_stream::ChunkSink>(transport_, std::move(writer),
      std::move(sink_options));

    StreamOptions options;
    options.description = description;
    options.queue_frames = queue_frames();
    options.handle = msg->handle;
    auto audio_stream = std::make_unique<AudioStream>(
            std::move(tts_source), std::move(chunk_sink), std::move(options));

    if (auto start_result = audio_stream->start()) {
      RCLCPP_ERROR(rcl_logger, "Cannot start <%s>: %s", description.c_str(),
        start_result->c_str());
      return;
    }
    audio_streams_.push_back(std::move(audio_stream));
  }

private:
  std::size_t queue_frames()
  {
    const auto frames = get_parameter("stream_queue_frames").as_int();
    return frames > 0 ? static_cast<std::size_t>(frames) : STREAM_QUEUE_FRAMES;
  }

  // Declared before the streams so it is destroyed after them. Streams also hold the engines
  // they use, so engines outlive the streams regardless.
  std::unique_ptr<audio2_stream::NodeTtsEngines> tts_engines_;
  rclcpp::Subscription<audio2_stream_msgs::msg::TtsRequest>::SharedPtr tts_request_subscriber_;
  // The streams being sent, oldest first
  std::vector<std::unique_ptr<AudioStream>> audio_streams_;
  std::size_t failed_streams_ = 0;
  audio2_stream::logging::LogFramesCallbackHandle::SharedPtr log_frames_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<audio2_stream::NodeDiagnostics> diagnostics_;
  std::string tts_topic_;
  std::string frame_id_;
  // How the audio is sent (audio_transport)
  std::shared_ptr<audio2_stream::AudioTransport> transport_;
  // A writer to tts_topic_ that sends nothing, opened at startup to keep the endpoint open
  // between requests
  std::unique_ptr<audio2_stream::ChunkWriter> idle_writer_;
  rclcpp::OnShutdownCallbackHandle shutdown_callback_;
};

#endif  // NODES__AUDIO2_TTS_NODE_HPP_
