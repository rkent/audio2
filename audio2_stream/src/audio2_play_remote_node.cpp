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

#include <sndfile.h>

#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <fstream>
#include <memory>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/logging.hpp"
#include "boost/lockfree/spsc_queue.hpp"
#include "audio2_stream_msgs/msg/play_file.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "nodes/node_main.hpp"

static auto rcl_logger = rclcpp::get_logger("audio2_play_remote");

class Audio2PlayRemoteNode : public rclcpp::Node {
public:
  Audio2PlayRemoteNode()
  : Node("audio2_play_remote_node")
  {
        // Parameters
    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Number of frames per audio chunk in the stream";
    param_desc.additional_constraints = "Must be a positive integer.";
    param_desc.read_only = false;
    this->declare_parameter<int>("stream_queue_frames", STREAM_QUEUE_FRAMES, param_desc);

    log_frames_callback_ = audio2_stream::logging::declare_log_frames_parameter(*this);

        // Subscriber for local PlayFile messages

    play_file_remote_subscriber_ = this->create_subscription<audio2_stream_msgs::msg::PlayFile>(
            "play_file_remote", 10,
            std::bind(&Audio2PlayRemoteNode::play_file_remote_callback, this,
      std::placeholders::_1));

        // Register shutdown callback
    rclcpp::on_shutdown(
            std::bind(&Audio2PlayRemoteNode::stop_streams_callback, this));

        // Timer to check and clean up finished streams
        // Timer to check and clean up finished streams
    timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&Audio2PlayRemoteNode::check_streams_callback, this));

    RCLCPP_INFO(rcl_logger, "Audio2PlayRemoteNode initialized.");
  }

  void check_streams_callback()
  {
    for (std::size_t i = audio_streams_.size(); i-- > 0; ) {
      auto & stream = audio_streams_[i];
      // A MessageSink does not complete the shutdown when its stream ends, so finish it here.
      // Its threads have ended or are about to, so this does not wait long.
      if (stream->sink_done_.load() && !stream->shutdown_complete_.load()) {
        stream->shutdown();
      }
      if (stream->shutdown_complete_.load()) {
        erase_stream(i);
      }
    }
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
      auto * file_source = dynamic_cast<SndFileSource *>(audio_streams_[i]->source_.get());
      if (file_source && file_source->file_path() == path && topics_[i] == topic) {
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

        // Create the message publisher
    auto publisher = this->create_publisher<audio2_stream_msgs::msg::AudioChunk>(msg->topic,
      AUDIO_CHUNK_QOS);
    int channels = snd_file_source->sndfileh_.channels();
    int samplerate = snd_file_source->sndfileh_.samplerate();
    int sndfile_format = snd_file_source->sndfileh_.format();
    RCLCPP_INFO(rcl_logger, "Opened file %s: channels=%d, samplerate=%d, format=0x%X",
            file_path.c_str(), channels, samplerate, sndfile_format);

        // Open the playback device
    std::unique_ptr<MessageSink> message_sink = std::make_unique<MessageSink>(
            msg->topic,
            SF_FORMAT_DEFAULT,
            publisher,
            file_path,
            msg->handle,
            get_clock()
    );

    auto audio_stream = std::make_unique<AudioStream>(
            std::move(snd_file_source),
            std::move(message_sink),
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
  std::unique_ptr<MessageSource> message_source_;
  audio2_stream::logging::LogFramesCallbackHandle::SharedPtr log_frames_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<std::jthread> check_thread_;
};


static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Audio2PlayRemoteNode>();
  rclcpp::spin(node);
  RCLCPP_INFO(rcl_logger, "Audio2PlayRemoteNode shutting down...");
  // Ctrl-C under ros2 launch sends SIGINT twice (from the terminal and from launch), and a
  // second one must not kill the process during cleanup. Release the node (closing streams and
  // the audio device) while rclcpp's handler still absorbs SIGINT, then ignore SIGINT once
  // rclcpp::shutdown() restores the default action, for the remaining middleware teardown.
  node.reset();
  rclcpp::shutdown();
  std::signal(SIGINT, SIG_IGN);
  return 0;
}

int main(int argc, char ** argv)
{
  return run_node_main("audio2_play_remote_node", run, argc, argv);
}
