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

// The audio2_play_remote_node node, run by the audio2_play_remote_node executable and loaded as
// the component audio2_stream::PlayRemoteNode
#ifndef NODES__AUDIO2_PLAY_REMOTE_NODE_HPP_
#define NODES__AUDIO2_PLAY_REMOTE_NODE_HPP_

#include <sndfile.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/ChunkSink.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/logging.hpp"
#include "nodes/node_diagnostics.hpp"
#include "nodes/node_transport.hpp"
#include "audio2_stream_msgs/msg/play_file.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"

class Audio2PlayRemoteNode : public rclcpp::Node
{
public:
  static inline const rclcpp::Logger rcl_logger = rclcpp::get_logger("audio2_play_remote");

  explicit Audio2PlayRemoteNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("audio2_play_remote_node", options)
  {
        // Parameters
    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Number of frames per audio chunk in the stream";
    param_desc.additional_constraints = "Must be a positive integer.";
    param_desc.read_only = false;
    this->declare_parameter<int>("stream_queue_frames", STREAM_QUEUE_FRAMES, param_desc);

    audio2_stream::declare_chunk_encoding_parameter(*this);
    audio2_stream::declare_chunk_qos_parameters(*this);
    transport_ = audio2_stream::node_transport(*this);
    {
      rcl_interfaces::msg::ParameterDescriptor frame_desc;
      frame_desc.description =
        "Frame for the header.frame_id of the chunks published, such as where they are played";
      frame_desc.additional_constraints = "Empty for none.";
      frame_desc.read_only = true;
      frame_id_ = this->declare_parameter<std::string>("frame_id", "", frame_desc);
    }

    log_frames_callback_ = audio2_stream::logging::declare_log_frames_parameter(*this);

        // Subscriber for local PlayFile messages

    play_file_remote_subscriber_ = this->create_subscription<audio2_stream_msgs::msg::PlayFile>(
            "play_file_remote", 10,
            std::bind(&Audio2PlayRemoteNode::play_file_remote_callback, this,
      std::placeholders::_1));

        // Register shutdown callback, removed again when the node is destroyed (as when a
        // component container unloads it)
    shutdown_callback_ = get_node_base_interface()->get_context()->add_on_shutdown_callback(
            std::bind(&Audio2PlayRemoteNode::stop_streams_callback, this));

        // Timer to check and clean up finished streams
    timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&Audio2PlayRemoteNode::check_streams_callback, this));
    diagnostics_ = std::make_unique<audio2_stream::NodeDiagnostics>(*this,
        [this](std::vector<audio2_stream::NodeDiagnostics::Status> & statuses) {
          fill_diagnostics(statuses);
        });

    RCLCPP_INFO(rcl_logger, "Audio2PlayRemoteNode initialized.");
  }

  ~Audio2PlayRemoteNode() override
  {
    get_node_base_interface()->get_context()->remove_on_shutdown_callback(shutdown_callback_);
    stop_streams_callback();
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
        erase_stream(i);
      }
    }
  }

  // The streams being sent, for /diagnostics
  void fill_diagnostics(std::vector<audio2_stream::NodeDiagnostics::Status> & statuses)
  {
    using audio2_stream::NodeDiagnostics;
    using Status = NodeDiagnostics::Status;
    Status status = NodeDiagnostics::make("remote playback", Status::OK,
        audio_streams_.empty() ? "Idle" : "Sending");
    NodeDiagnostics::add(status, "streams", std::to_string(audio_streams_.size()));
    std::string topics;
    for (const auto & topic : topics_) {
      topics += (topics.empty() ? "" : ", ") + topic;
    }
    NodeDiagnostics::add(status, "topics", topics);
    statuses.push_back(std::move(status));
  }

  void erase_stream(std::size_t i)
  {
    audio_streams_.erase(audio_streams_.begin() + i);
    topics_.erase(topics_.begin() + i);
  }

  // Stop the streams playing the file at path to topic. Shutting a stream down publishes its
  // end-of-stream chunk. Waits for the streams' threads, which end within about a chunk.
  void stop_file(const std::string & path, const std::string & topic)
  {
    std::size_t stopped = 0;
    for (std::size_t i = audio_streams_.size(); i-- > 0; ) {
      if (audio_streams_[i]->file_path() == path && topics_[i] == topic) {
        audio_streams_[i]->shutdown();
        erase_stream(i);
        ++stopped;
      }
    }
    if (stopped == 0) {
      RCLCPP_WARN(rcl_logger, "No stream is playing <%s> to topic '%s' to stop",
        path.c_str(), topic.c_str());
      return;
    }
    RCLCPP_INFO(rcl_logger, "Stopped %zu streams playing <%s> to topic '%s'",
      stopped, path.c_str(), topic.c_str());
  }

  void stop_streams_callback()
  {
    for (auto & stream : audio_streams_) {
      stream->shutdown();
    }
    audio_streams_.clear();
    topics_.clear();
  }

  void play_file_remote_callback(const audio2_stream_msgs::msg::PlayFile::SharedPtr msg)
  {
    using audio2_stream_msgs::msg::PlayFile;
    RCLCPP_INFO(rcl_logger, "Received PlayFile message for remote: path=%s, play_type=%d",
            msg->path.c_str(), msg->play_type);
    auto file_path = msg->path;

    if (msg->play_type == PlayFile::PLAY_STOP) {
      stop_file(file_path, msg->topic);
      return;
    }
    if (msg->play_type != PlayFile::PLAY_ONCE && msg->play_type != PlayFile::PLAY_LOOP) {
      RCLCPP_WARN(rcl_logger, "Unknown play_type %d for <%s>, playing it once",
        msg->play_type, file_path.c_str());
    }

        // Open the local file
    std::unique_ptr<SndFileSource> snd_file_source = std::make_unique<SndFileSource>(file_path);
    snd_file_source->loop_ = msg->play_type == PlayFile::PLAY_LOOP;
    auto open_result = snd_file_source->open();
    if (open_result.has_value()) {
      RCLCPP_ERROR(rcl_logger, "Cannot open file <%s>: %s", file_path.c_str(),
        open_result.value().c_str());
      return;
    }

        // The writer that sends the file's audio
    std::unique_ptr<audio2_stream::ChunkWriter> writer;
    if (auto err = transport_->open_writer(msg->topic, writer)) {
      RCLCPP_ERROR(rcl_logger, "Cannot send <%s> to %s: %s", file_path.c_str(),
        msg->topic.c_str(), err->c_str());
      return;
    }
    int channels = snd_file_source->sndfileh_.channels();
    int samplerate = snd_file_source->sndfileh_.samplerate();
    int sndfile_format = snd_file_source->sndfileh_.format();
    RCLCPP_INFO(rcl_logger, "Opened file %s: channels=%d, samplerate=%d, format=0x%X",
            file_path.c_str(), channels, samplerate, sndfile_format);

    audio2_stream::ChunkSink::Options options;
    options.description = file_path;
    options.handle = msg->handle;
    options.frame_id = frame_id_;
    options.clock = get_clock();
    auto chunk_sink = std::make_unique<audio2_stream::ChunkSink>(transport_, std::move(writer),
      options);

    auto audio_stream = std::make_unique<AudioStream>(
            std::move(snd_file_source),
            std::move(chunk_sink),
            std::string("Remote playback of ") + file_path,
            get_parameter("stream_queue_frames").as_int()
    );

    auto start_result = audio_stream->start();
    if (start_result.has_value()) {
      RCLCPP_ERROR(rcl_logger, "Cannot start remote playback of <%s>: %s", file_path.c_str(),
        start_result->c_str());
      return;
    }
    audio_streams_.push_back(std::move(audio_stream));
    topics_.push_back(msg->topic);

    RCLCPP_INFO(rcl_logger, "Enqueued file for remote playback '%s'", file_path.c_str());
  }

private:
  rclcpp::Subscription<audio2_stream_msgs::msg::PlayFile>::SharedPtr play_file_remote_subscriber_;
  std::vector<std::unique_ptr<AudioStream>> audio_streams_;
  // The topic each stream in audio_streams_ publishes to, at the same index
  std::vector<std::string> topics_;
  audio2_stream::logging::LogFramesCallbackHandle::SharedPtr log_frames_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<audio2_stream::NodeDiagnostics> diagnostics_;
  std::string frame_id_;
  // How the audio is sent (audio_transport)
  std::shared_ptr<audio2_stream::AudioTransport> transport_;
  rclcpp::OnShutdownCallbackHandle shutdown_callback_;
};

#endif  // NODES__AUDIO2_PLAY_REMOTE_NODE_HPP_
