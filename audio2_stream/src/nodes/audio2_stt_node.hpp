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

// The audio2_stt_node node: transcribes audio streamed as AudioChunk messages with a
// speech-to-text engine, and publishes what it recognizes as SttResult messages
#ifndef NODES__AUDIO2_STT_NODE_HPP_
#define NODES__AUDIO2_STT_NODE_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <utility>
#include <vector>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/SttEngineRegistry.hpp"
#include "audio2_stream/ChunkInput.hpp"
#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream/SttStream.hpp"
#include "audio2_stream/config.hpp"
#include "audio2_stream/logging.hpp"
#include "nodes/node_diagnostics.hpp"
#include "nodes/node_transport.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/stt_result.hpp"

class Audio2SttNode : public rclcpp::Node
{
public:
  static inline const rclcpp::Logger rcl_logger = rclcpp::get_logger("audio2_stt");
  using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
  using SttResult = audio2_stream_msgs::msg::SttResult;
  using Clock = std::chrono::steady_clock;
  // How long a stream that is stopping at shutdown has to finish transcribing
  static constexpr std::chrono::milliseconds SHUTDOWN_TIMEOUT{2000};

  explicit Audio2SttNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("audio2_stt_node", options)
  {
    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Topic of AudioChunk messages to transcribe";
    param_desc.read_only = true;
    const auto audio_topic = this->declare_parameter<std::string>("audio_topic",
        "capture_audio_chunks", param_desc);

    param_desc.description = "Speech-to-text provider (engine) to use";
    param_desc.additional_constraints =
      "If it is empty or not installed, the first installed engine other than level is used.";
    param_desc.read_only = true;
    this->declare_parameter<std::string>(
      audio2_stream::SttEngineRegistry::DEFAULT_PROVIDER_PARAMETER,
      audio2_stream::SttEngineRegistry::DEFAULT_PROVIDER, param_desc);

    param_desc.description = "Model for the engine to use";
    param_desc.additional_constraints = "Its meaning is up to the engine; empty for its default.";
    param_desc.read_only = true;
    this->declare_parameter<std::string>("stt_model", "", param_desc);

    param_desc.description = "Language of the speech, such as en";
    param_desc.additional_constraints =
      "Empty for the engine's default; some engines can detect the language.";
    param_desc.read_only = true;
    this->declare_parameter<std::string>("stt_language", "", param_desc);

    param_desc.description = "Text to prime recognition with, such as names and words that may "
      "come up";
    param_desc.additional_constraints =
      "May be changed at any time: it applies to the next speech. Engines that take no prompt "
      "ignore it.";
    param_desc.read_only = false;
    this->declare_parameter<std::string>("stt_prompt", "", param_desc);

    param_desc.description = "Initialize the engine at startup, rather than for the first stream";
    param_desc.additional_constraints = "Loading a model can take a while.";
    param_desc.read_only = true;
    const bool preload = this->declare_parameter<bool>("stt_preload", true, param_desc);

    param_desc.description = "A stream with no chunk for this long has ended, in seconds";
    param_desc.additional_constraints = "Its remaining speech is then transcribed.";
    param_desc.read_only = true;
    idle_timeout_ = std::chrono::duration<double>(
      this->declare_parameter<double>("idle_timeout", 2.0, param_desc));

    log_frames_callback_ = audio2_stream::logging::declare_log_frames_parameter(*this);

    engines_ = std::make_unique<audio2_stream::SttEngineRegistry>(*this);
    slot_ = engines_->find("");
    if (!slot_) {
      RCLCPP_ERROR(rcl_logger, "No speech-to-text engine to use: nothing will be transcribed");
    } else if (preload) {
      // In a thread of its own, since loading a model can take a while
      preload_thread_ = std::make_unique<std::thread>([this, slot = slot_]() {
            slot->ensure_ready(preload_stop_);  // Logs the result
          });
    }

    result_publisher_ = this->create_publisher<SttResult>("stt_result", 10);
    audio2_stream::declare_chunk_qos_parameters(*this);
    if (auto err = audio2_stream::ChunkInput::open(*this, audio2_stream::node_transport(*this),
        audio_topic,
      [this](audio2_stream::ChunkEvent chunk) {audio_callback(std::move(chunk));}, chunk_input_))
    {
      throw std::invalid_argument("Cannot receive audio chunks: " + *err);
    }
    // For diagnostics: a topic as remapped, or another transport's endpoint
    audio_endpoint_ = get_parameter(audio2_stream::AudioTransportRegistry::TRANSPORT_PARAMETER)
      .as_string() == audio2_stream::AudioTransportRegistry::ROS_TRANSPORT ?
      get_node_topics_interface()->resolve_topic_name(audio_topic) : audio_topic;
    timer_ = this->create_wall_timer(std::chrono::milliseconds(200),
        [this]() {idle_callback();});
    diagnostics_ = std::make_unique<audio2_stream::NodeDiagnostics>(*this,
        [this](std::vector<audio2_stream::NodeDiagnostics::Status> & statuses) {
          fill_diagnostics(statuses);
        });
    shutdown_callback_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {finish_all();});

    RCLCPP_INFO(rcl_logger, "Audio2SttNode initialized: transcribing topic %s with %s",
      audio_topic.c_str(), slot_ ? slot_->name().c_str() : "nothing");
  }

  ~Audio2SttNode() override
  {
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_callback_);
    chunk_input_.reset();
    streams_.clear();
    if (preload_thread_) {
      // An engine's initialize() cannot be interrupted, but a wait for it can
      preload_stop_.store(true);
      slot_->wake();
      preload_thread_->join();
    }
  }

  // Streams being transcribed, including failed ones waiting to be retried
  std::size_t stream_count()
  {
    std::lock_guard<std::mutex> lock(streams_mutex_);
    return streams_.size();
  }

private:
  using UuidKey = audio2_stream::StreamId;

  struct Stream
  {
    std::unique_ptr<audio2_stream::SttStream> stt;
    // When the stream was first seen to have failed
    std::optional<Clock::time_point> failed_at;
  };

  void audio_callback(audio2_stream::ChunkEvent chunk)
  {
    if (!slot_ || stopping_) {
      return;
    }
    static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
    const auto now = Clock::now();
    std::lock_guard<std::mutex> lock(streams_mutex_);
    auto found = streams_.find(chunk.stream_id);
    if (found == streams_.end()) {
      if (chunk.end) {
        return;
      }
      found = streams_.emplace(chunk.stream_id, Stream{make_stream(chunk), {}}).first;
    }
    if (auto problem = found->second.stt->feed(std::move(chunk), now)) {
      RCLCPP_WARN_THROTTLE(rcl_logger, throttle_clock, 1000, "%s", problem->c_str());
    }
  }

  // A stream for the chunks of first's stream, first among them
  std::unique_ptr<audio2_stream::SttStream> make_stream(const audio2_stream::ChunkEvent & first)
  {
    const std::string description = first.description;
    unique_identifier_msgs::msg::UUID uuid;
    uuid.uuid = first.stream_id;
    const std::string frame_id = first.frame_id;
    audio2_stream::SttParams params;
    params.model = get_parameter("stt_model").as_string();
    params.language = get_parameter("stt_language").as_string();
    params.description = description;
    // Called from the stream's thread; parameters are safe to read from any thread, and streams
    // end before the node does
    params.prompt = [this]() {return get_parameter("stt_prompt").as_string();};
    const std::string provider = slot_->name();
    auto on_result = [this, provider, description, uuid, frame_id](
      const audio2_stream::SttTranscript & transcript, const rclcpp::Time & start,
      const rclcpp::Time & end) {
        publish(transcript, start, end, provider, description, uuid, frame_id);
      };
    return std::make_unique<audio2_stream::SttStream>(slot_, params, on_result,
        audio2_stream::SttStream::Options{});
  }

  // The engine's status, for /diagnostics
  void fill_diagnostics(std::vector<audio2_stream::NodeDiagnostics::Status> & statuses)
  {
    using audio2_stream::NodeDiagnostics;
    using Status = NodeDiagnostics::Status;
    if (!slot_) {
      statuses.push_back(NodeDiagnostics::make("speech to text", Status::ERROR,
        "No speech-to-text engine is installed"));
      return;
    }
    const std::string state = slot_->state_name();
    const auto error = slot_->last_error();
    Status status = error ?
      NodeDiagnostics::make("speech to text", Status::ERROR, "Engine " + state + ": " + *error) :
      NodeDiagnostics::make("speech to text", Status::OK, "Engine " + state);
    status.hardware_id = slot_->name();
    NodeDiagnostics::add(status, "provider", slot_->name());
    NodeDiagnostics::add(status, "engine", state);
    NodeDiagnostics::add(status, "topic", audio_endpoint_);
    std::size_t streams = 0;
    {
      std::lock_guard<std::mutex> lock(streams_mutex_);
      streams = streams_.size();
    }
    NodeDiagnostics::add(status, "streams", std::to_string(streams));
    statuses.push_back(std::move(status));
  }

  // Called from a stream's thread
  void publish(
    const audio2_stream::SttTranscript & transcript, const rclcpp::Time & start,
    const rclcpp::Time & end, const std::string & provider, const std::string & description,
    const unique_identifier_msgs::msg::UUID & uuid, const std::string & frame_id)
  {
    // Partial results come only when an engine is asked for them (such as with
    // whisper.partial_interval_s or sherpa.partial_interval_s), so they are logged as finals are
    if (transcript.is_final) {
      RCLCPP_INFO(rcl_logger, "Heard <%s>: %s", description.c_str(), transcript.text.c_str());
    } else {
      RCLCPP_INFO(rcl_logger, "Hearing <%s>: %s", description.c_str(), transcript.text.c_str());
    }
    SttResult msg;
    msg.header.stamp = start;
    msg.header.frame_id = frame_id;
    msg.stream_uuid = uuid;
    msg.description = description;
    msg.provider = provider;
    msg.text = transcript.text;
    msg.is_final = transcript.is_final;
    msg.end_time = end;
    msg.language = transcript.language;
    msg.confidence = transcript.confidence;
    result_publisher_->publish(msg);
  }

  // End streams that have gone quiet, and remove streams that have ended. A failed stream is
  // kept for a while, ignoring its chunks, so a stream that keeps going is not restarted (and
  // the engine not retried) with every chunk.
  void idle_callback()
  {
    const auto now = Clock::now();
    std::lock_guard<std::mutex> lock(streams_mutex_);
    for (auto it = streams_.begin(); it != streams_.end(); ) {
      auto & stream = it->second;
      if (!stream.stt->done()) {
        if (now - stream.stt->last_chunk() > idle_timeout_) {
          stream.stt->finish();
        }
        ++it;
        continue;
      }
      if (!stream.stt->error()) {
        it = streams_.erase(it);
        continue;
      }
      if (!stream.failed_at) {
        stream.failed_at = now;
      }
      if (now - *stream.failed_at > audio2_stream::SttEngineRegistry::DEFAULT_RETRY_INTERVAL) {
        it = streams_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // At shutdown: transcribe the speech each stream has so far, waiting a little for it
  void finish_all()
  {
    stopping_ = true;
    // Called from the thread shutting down the context, while the executor may still be
    // delivering chunks
    std::lock_guard<std::mutex> lock(streams_mutex_);
    for (auto & entry : streams_) {
      entry.second.stt->finish();
    }
    const auto deadline = Clock::now() + SHUTDOWN_TIMEOUT;
    for (auto & entry : streams_) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now());
      if (!entry.second.stt->wait_done(std::max(left, std::chrono::milliseconds(0)))) {
        RCLCPP_WARN(rcl_logger, "Speech-to-text of <%s> did not finish in time; abandoned",
          entry.second.stt->description().c_str());
      }
      entry.second.stt->stop();
    }
  }

  std::unique_ptr<audio2_stream::SttEngineRegistry> engines_;
  // The engine used, or nullptr if there is none
  std::shared_ptr<audio2_stream::SttEngineSlot> slot_;
  std::chrono::duration<double> idle_timeout_{2.0};
  std::atomic<bool> preload_stop_{false};
  std::unique_ptr<std::thread> preload_thread_;
  std::atomic<bool> stopping_{false};
  // Declared after what their callbacks use, so they are destroyed first
  rclcpp::Publisher<SttResult>::SharedPtr result_publisher_;
  std::mutex streams_mutex_;
  std::map<UuidKey, Stream> streams_;
  // The audio chunks to transcribe (audio_topic), and where they come from
  std::unique_ptr<audio2_stream::ChunkInput> chunk_input_;
  std::string audio_endpoint_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<audio2_stream::NodeDiagnostics> diagnostics_;
  audio2_stream::logging::LogFramesCallbackHandle::SharedPtr log_frames_callback_;
  rclcpp::PreShutdownCallbackHandle shutdown_callback_;
};

#endif  // NODES__AUDIO2_STT_NODE_HPP_
