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

// The audio2_record_node node: records audio streamed as AudioChunk messages to sound files
#ifndef NODES__AUDIO2_RECORD_NODE_HPP_
#define NODES__AUDIO2_RECORD_NODE_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <utility>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/ChunkRecorder.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream/config.hpp"
#include "audio2_stream/logging.hpp"
#include "nodes/node_diagnostics.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/record_file.hpp"

class Audio2RecordNode : public rclcpp::Node
{
public:
  static inline const rclcpp::Logger rcl_logger = rclcpp::get_logger("audio2_record");
  using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
  using RecordFile = audio2_stream_msgs::msg::RecordFile;

  explicit Audio2RecordNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("audio2_record_node", options)
  {
    chunk_qos_ = audio2_stream::declare_chunk_qos_parameters(*this);
    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Topics of AudioChunk messages to record";
    param_desc.additional_constraints =
      "Recorded from startup if auto_record is true. The first is also the topic of a RecordFile "
      "command that names none.";
    param_desc.read_only = true;
    this->declare_parameter<std::vector<std::string>>("audio_topics",
      std::vector<std::string>{"capture_audio_chunks"}, param_desc);

    param_desc.description = "Record audio_topics from startup";
    param_desc.additional_constraints =
      "If false, nothing is recorded until a RecordFile RECORD_START command.";
    param_desc.read_only = true;
    this->declare_parameter<bool>("auto_record", true, param_desc);

    param_desc.description = "File name pattern for recordings";
    param_desc.additional_constraints =
      "Placeholders {time}, {description}, {uuid}, {n}. Ends in .wav, .flac, .ogg, .opus or "
      ".mp3, which chooses the format. Directories are created; a leading ~/ is the home "
      "directory.";
    param_desc.read_only = true;
    this->declare_parameter<std::string>("file_pattern",
      "audio2_recordings/{time}_{description}.wav", param_desc);

    param_desc.description = "Longest recording of a stream, in seconds, over all its files";
    param_desc.additional_constraints =
      "The rest of a longer stream is not recorded. 0 for no limit.";
    param_desc.read_only = true;
    this->declare_parameter<double>("max_seconds", 0.0, param_desc);

    param_desc.description = "Longest recording file, in seconds";
    param_desc.additional_constraints =
      "A longer stream continues in a new file. 0 for no limit.";
    param_desc.read_only = true;
    this->declare_parameter<double>("split_seconds", 0.0, param_desc);

    log_frames_callback_ = audio2_stream::logging::declare_log_frames_parameter(*this);

    record_file_subscriber_ = this->create_subscription<RecordFile>("record_file", 10,
        [this](const RecordFile::SharedPtr msg) {record_file_callback(*msg);});

    timer_ = this->create_wall_timer(std::chrono::milliseconds(200),
        [this]() {close_idle_callback();});
    diagnostics_ = std::make_unique<audio2_stream::NodeDiagnostics>(*this,
        [this](std::vector<audio2_stream::NodeDiagnostics::Status> & statuses) {
          fill_diagnostics(statuses);
        });

    if (get_parameter("auto_record").as_bool()) {
      const auto topics = get_parameter("audio_topics").as_string_array();
      for (const auto & topic : topics) {
        start_recording(topic, get_parameter("file_pattern").as_string(),
          get_parameter("max_seconds").as_double(), get_parameter("split_seconds").as_double());
      }
    }
    RCLCPP_INFO(rcl_logger, "Audio2RecordNode initialized.");
  }

  // Closes the files. Not done in a pre-shutdown callback: that runs on the thread shutting down
  // the context while the executor may still be feeding the recorders, which are not thread safe.
  // Ctrl-C or ~/shutdown ends the spin, and main then destroys the node on its own thread.
  ~Audio2RecordNode() override
  {
    stop_all();
  }

  // Start recording the streams on topic to files named by pattern. Returns false if the topic
  // is already being recorded or the pattern is not usable.
  bool start_recording(
    const std::string & topic, const std::string & pattern, double max_seconds,
    double split_seconds)
  {
    if (recordings_.count(topic)) {
      RCLCPP_WARN(rcl_logger, "Already recording topic %s", topic.c_str());
      return false;
    }
    audio2_stream::ChunkRecorder::Options options;
    options.pattern = pattern;
    options.max_seconds = max_seconds;
    options.split_seconds = split_seconds;
    std::unique_ptr<audio2_stream::ChunkRecorder> recorder;
    try {
      recorder = std::make_unique<audio2_stream::ChunkRecorder>(options);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(rcl_logger, "%s", e.what());
      return false;
    }
    recorder->on_opened = [](const audio2_stream::ChunkRecorder::FileEvent & event) {
        RCLCPP_INFO(rcl_logger, "Recording <%s> to %s: %d Hz, %d channels",
          event.description.c_str(), event.path.c_str(), event.samplerate, event.channels);
      };
    recorder->on_closed = [](const audio2_stream::ChunkRecorder::FileEvent & event) {
        RCLCPP_INFO(rcl_logger, "Closed %s: %.2f s%s", event.path.c_str(),
          event.samplerate > 0 ? static_cast<double>(event.frames) / event.samplerate : 0.0,
          event.reached_max ? " (max_seconds reached; the rest of the stream is not recorded)" :
          "");
      };
    Recording recording;
    recording.recorder = std::move(recorder);
    auto * recorder_raw = recording.recorder.get();
    recording.subscription = this->create_subscription<AudioChunk>(topic, chunk_qos_,
        [recorder_raw, topic](const AudioChunk::SharedPtr msg) {
          RCLCPP_DEBUG(audio2_stream::logging::frames(), "Recording chunk %u of %zu bytes",
          msg->stream.sequence, msg->data.size());
          static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
          audio2_stream::ChunkEvent chunk;
          auto problem = audio2_stream::decode_chunk(*msg, chunk);
          if (problem) {
            problem = "cannot decode chunk " + std::to_string(msg->stream.sequence) + ": " +
            *problem;
          } else {
            problem = recorder_raw->feed(chunk, std::chrono::steady_clock::now());
          }
          if (problem) {
            RCLCPP_WARN_THROTTLE(rcl_logger, throttle_clock, 1000, "Topic %s: %s",
            topic.c_str(), problem->c_str());
          }
        });
    recordings_.emplace(topic, std::move(recording));
    RCLCPP_INFO(rcl_logger, "Recording topic %s to %s", topic.c_str(), pattern.c_str());
    return true;
  }

  // Stop recording topic, closing its files. Returns false if it was not being recorded.
  bool stop_recording(const std::string & topic)
  {
    auto found = recordings_.find(topic);
    if (found == recordings_.end()) {
      RCLCPP_WARN(rcl_logger, "Not recording topic %s, so cannot stop it", topic.c_str());
      return false;
    }
    found->second.recorder->stop();
    recordings_.erase(found);
    RCLCPP_INFO(rcl_logger, "Stopped recording topic %s", topic.c_str());
    return true;
  }

  void record_file_callback(const RecordFile & msg)
  {
    std::string topic = msg.topic;
    if (topic.empty()) {
      const auto topics = get_parameter("audio_topics").as_string_array();
      if (topics.empty()) {
        RCLCPP_ERROR(rcl_logger, "RecordFile names no topic, and audio_topics is empty");
        return;
      }
      topic = topics.front();
    }
    switch (msg.command) {
      case RecordFile::RECORD_START:
        start_recording(topic,
          msg.path.empty() ? get_parameter("file_pattern").as_string() : msg.path,
          msg.max_seconds > 0.0f ? static_cast<double>(msg.max_seconds) :
          get_parameter("max_seconds").as_double(),
          msg.split_seconds > 0.0f ? static_cast<double>(msg.split_seconds) :
          get_parameter("split_seconds").as_double());
        break;
      case RecordFile::RECORD_STOP:
        stop_recording(topic);
        break;
      default:
        RCLCPP_ERROR(rcl_logger, "Unknown RecordFile command %d", msg.command);
        break;
    }
  }

  void close_idle_callback()
  {
    const auto now = std::chrono::steady_clock::now();
    for (auto & entry : recordings_) {
      entry.second.recorder->close_idle(now);
    }
  }

  void stop_all()
  {
    for (auto & entry : recordings_) {
      entry.second.recorder->stop();
    }
    recordings_.clear();
  }

private:
  // The recordings, for /diagnostics
  void fill_diagnostics(std::vector<audio2_stream::NodeDiagnostics::Status> & statuses)
  {
    using audio2_stream::NodeDiagnostics;
    using Status = NodeDiagnostics::Status;
    Status status = NodeDiagnostics::make("recording", Status::OK,
        recordings_.empty() ? "Not recording" : "Recording");
    std::string topics;
    std::size_t files = 0;
    for (const auto & [topic, recording] : recordings_) {
      topics += (topics.empty() ? "" : ", ") + topic;
      files += recording.recorder->open_files();
    }
    NodeDiagnostics::add(status, "topics", topics);
    NodeDiagnostics::add(status, "open_files", std::to_string(files));
    statuses.push_back(std::move(status));
  }

  struct Recording
  {
    std::unique_ptr<audio2_stream::ChunkRecorder> recorder;
    // Declared after the recorder its callback uses, so it is destroyed first
    rclcpp::Subscription<AudioChunk>::SharedPtr subscription;
  };

  // Recordings by topic
  std::map<std::string, Recording> recordings_;
  // QoS of the audio chunk topics (chunk_qos_* parameters)
  rclcpp::QoS chunk_qos_{1};
  rclcpp::Subscription<RecordFile>::SharedPtr record_file_subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<audio2_stream::NodeDiagnostics> diagnostics_;
  audio2_stream::logging::LogFramesCallbackHandle::SharedPtr log_frames_callback_;
};

#endif  // NODES__AUDIO2_RECORD_NODE_HPP_
