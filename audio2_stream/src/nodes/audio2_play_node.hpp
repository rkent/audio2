// Copyright (c) 2025 R. Kent James <kent@caspia.com>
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

// The audio2_play_node node, shared by the audio2_play_node and audio2_node executables
#ifndef NODES__AUDIO2_PLAY_NODE_HPP_
#define NODES__AUDIO2_PLAY_NODE_HPP_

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
#include <utility>
#include <functional>
#include <array>
#include <deque>
#include <map>
#include <chrono>
#include <optional>
#include <tuple>
#include <variant>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/logging.hpp"
#include "audio2_stream/stream_policy.hpp"
#include "boost/lockfree/spsc_queue.hpp"
#include "audio2_stream/IAudioDeviceProxy.hpp"
#include "audio2_stream/EchoReference.hpp"
#include "audio2_stream_msgs/msg/play_file.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/tts_provider.hpp"
#include "audio2_stream_msgs/msg/tts_request.hpp"
#include "audio2_stream_msgs/action/play.hpp"
#include "audio2_stream_msgs/action/say.hpp"
#include "nodes/node_diagnostics.hpp"

using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
using StreamHeader = audio2_stream_msgs::msg::StreamHeader;
// Key for maps indexed by stream UUID
using UuidKey = audio2_stream::StreamId;
using Say = audio2_stream_msgs::action::Say;
using Play = audio2_stream_msgs::action::Play;
using SayGoalHandle = rclcpp_action::ServerGoalHandle<Say>;
using PlayGoalHandle = rclcpp_action::ServerGoalHandle<Play>;
// The say and play actions share their result and feedback values; the node uses Say's
static_assert(Say::Result::DONE == Play::Result::DONE &&
  Say::Result::CANCELED == Play::Result::CANCELED &&
  Say::Result::STOPPED == Play::Result::STOPPED &&
  Say::Result::IGNORED == Play::Result::IGNORED &&
  Say::Result::FAILED == Play::Result::FAILED &&
  Say::Feedback::QUEUED == Play::Feedback::QUEUED &&
  Say::Feedback::PLAYING == Play::Feedback::PLAYING);

// For the play node's timeouts: wall time, not ROS time, which with use_sim_time can stand
// still or jump
using SteadyClock = std::chrono::steady_clock;

// Seconds from earlier to later
inline double seconds_between(SteadyClock::time_point earlier, SteadyClock::time_point later)
{
  return std::chrono::duration<double>(later - earlier).count();
}

// Chunks of a queued or draining chunk stream are fed to its audio queue only while it has at
// least this many free entries, so they are never dropped for lack of space.
static constexpr std::size_t BACKLOG_QUEUE_MARGIN = 10;
// Chunks of an ignored or cancelled stream are discarded until its end-of-stream chunk, or until
// no chunk has arrived for this long.
static constexpr double DROPPED_UUID_TIMEOUT_S = 10.0;
// A started chunk stream that has received no chunk for this long is ended as if its
// end-of-stream chunk had arrived, so a lost end-of-stream (e.g. the publisher died) cannot
// leave it running forever.
static constexpr double CHUNK_STREAM_TIMEOUT_S = 2.0;

class Audio2PlayNode : public rclcpp::Node
{
public:
  static inline const rclcpp::Logger rcl_logger = rclcpp::get_logger("audio2_play");

  // echo_reference: if set, every stream also adds the audio it plays to it, for echo
  // cancellation of audio captured in the same process (audio2_node)
  explicit Audio2PlayNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<audio2_stream::EchoReference> echo_reference = nullptr)
  : Node("audio2_play_node", options),
    echo_reference_(std::move(echo_reference))
  {
        // Parameters
    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Audio device name for playback";
    param_desc.additional_constraints =
      "An ALSA device name on Linux; on Windows \"default\", or part of a device's name or its ID.";
    param_desc.read_only = false;
    this->declare_parameter<std::string>("device_name", DEFAULT_DEVICE_NAME, param_desc);

    param_desc.description = "Number of frames per audio chunk in the stream";
    param_desc.additional_constraints = "Must be a positive integer.";
    param_desc.read_only = false;
    this->declare_parameter<int>("stream_queue_frames", STREAM_QUEUE_FRAMES, param_desc);

    param_desc.description = "Period of the playback device, in milliseconds";
    param_desc.additional_constraints =
      "Default 20 ms, a whole number of frames at the usual rates, which ALSA's rate conversion "
      "needs to be exact. 0 uses " + std::to_string(DEVICE_PERIOD_SIZE) + " frames at any sample "
      "rate. The device may round it, and a sound server (PipeWire, PulseAudio) may ignore it.";
    param_desc.read_only = false;
    param_desc.floating_point_range.resize(1);
    param_desc.floating_point_range[0].from_value = 0.0;
    param_desc.floating_point_range[0].to_value = 1000.0;
    this->declare_parameter<double>("device_period_ms", DEVICE_PERIOD_MS, param_desc);
    param_desc.floating_point_range.clear();

    param_desc.description = "Buffer of the playback device, in periods";
    param_desc.additional_constraints = "From 2 to 32. Longer buffers resist underruns but add "
      "latency.";
    param_desc.read_only = false;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].from_value = 2;
    param_desc.integer_range[0].to_value = 32;
    param_desc.integer_range[0].step = 1;
    this->declare_parameter<int>("device_buffer_periods", DEVICE_BUFFER_PERIODS, param_desc);
    param_desc.integer_range.clear();

    param_desc.description = "Text-to-speech engines to initialize at startup";
    param_desc.additional_constraints =
      "Provider names of engine plugins. Other engines are initialized on first use.";
    param_desc.read_only = true;
    this->declare_parameter<std::vector<std::string>>("tts_preload", std::vector<std::string>{},
      param_desc);

    param_desc.description = "Text-to-speech provider for requests that name none";
    param_desc.additional_constraints =
      "A provider name. If it is empty or not installed, a warning is logged and the first "
      "installed worker in name order (such as espeak) is used.";
    param_desc.read_only = true;
    this->declare_parameter<std::string>(
      audio2_stream::TtsEngineRegistry::DEFAULT_PROVIDER_PARAMETER,
      audio2_stream::TtsEngineRegistry::DEFAULT_PROVIDER, param_desc);

    param_desc.description = "Seconds a text-to-speech worker may take to start";
    param_desc.additional_constraints =
      "Time from starting a worker program until it reports it is ready (its models loaded).";
    param_desc.read_only = true;
    this->declare_parameter<double>("tts_worker_start_timeout", 60.0, param_desc);

    log_frames_callback_ = audio2_stream::logging::declare_log_frames_parameter(*this);

        // Text-to-speech engine plugins, constructed now and initialized on first use
    tts_engines_ = std::make_unique<audio2_stream::TtsEngineRegistry>(*this);
    preload_tts_engines(get_parameter("tts_preload").as_string_array());

        // Subscriber for TtsRequest messages
    tts_request_subscriber_ = this->create_subscription<audio2_stream_msgs::msg::TtsRequest>(
            "tts_request", 10,
            std::bind(&Audio2PlayNode::tts_request_callback, this, std::placeholders::_1));

        // Subscriber for local PlayFile messages
    play_file_local_subscriber_ = this->create_subscription<audio2_stream_msgs::msg::PlayFile>(
            "play_file_local", 10,
            std::bind(&Audio2PlayNode::play_file_local_callback, this, std::placeholders::_1));

        // Subscriber for audio chunks, each fed to its stream
    chunk_qos_ = audio2_stream::declare_chunk_qos_parameters(*this);
    chunk_subscriber_ = this->create_subscription<audio2_stream_msgs::msg::AudioChunk>(
            "play_audio_chunks", chunk_qos_,
            std::bind(&Audio2PlayNode::audio_chunk_callback, this, std::placeholders::_1));

        // Action servers, which report when the audio has played. Their callbacks are in the
        // node's default callback group, like the others, so never run at the same time as them.
    say_server_ = rclcpp_action::create_server<Say>(this, "say",
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Say::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<SayGoalHandle> goal) {return cancel_goal(goal);},
        [this](const std::shared_ptr<SayGoalHandle> goal) {say_accepted(goal);});
    play_server_ = rclcpp_action::create_server<Play>(this, "play",
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Play::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<PlayGoalHandle> goal) {return cancel_goal(goal);},
        [this](const std::shared_ptr<PlayGoalHandle> goal) {play_accepted(goal);});

        // Register shutdown callback, removed again when the node is destroyed
    shutdown_callback_ = get_node_base_interface()->get_context()->add_on_shutdown_callback(
            std::bind(&Audio2PlayNode::stop_streams_callback, this));

        // Timer to check and clean up finished streams
    timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&Audio2PlayNode::check_streams_callback, this));

    diagnostics_ = std::make_unique<audio2_stream::NodeDiagnostics>(*this,
        [this](std::vector<audio2_stream::NodeDiagnostics::Status> & statuses) {
          fill_diagnostics(statuses);
        });

    RCLCPP_INFO(rcl_logger, "Audio2PlayNode initialized.");
  }

  ~Audio2PlayNode() override
  {
    RCLCPP_INFO(rcl_logger, "Audio2PlayNode shutting down.");
    get_node_base_interface()->get_context()->remove_on_shutdown_callback(shutdown_callback_);
    stop_streams_callback();
    if (preload_thread_) {
      // An engine's initialize() cannot be interrupted, but waits for one can
      preload_stop_.store(true);
      for (const auto & name : tts_engines_->names()) {
        tts_engines_->find(name)->wake();
      }
      preload_thread_->join();
    }
  }

  // Initialize engines in a separate thread, since loading models can take a while
  void preload_tts_engines(const std::vector<std::string> & names)
  {
    if (names.empty()) {
      return;
    }
    std::vector<std::shared_ptr<audio2_stream::TtsEngineSlot>> slots;
    for (const auto & name : names) {
      if (auto slot = tts_engines_->find(name)) {
        slots.push_back(slot);
      } else {
        RCLCPP_WARN(rcl_logger, "Cannot preload text-to-speech engine %s: no such engine",
          name.c_str());
      }
    }
    preload_thread_ = std::make_unique<std::jthread>([this, slots]() {
          for (const auto & slot : slots) {
            if (preload_stop_.load()) {
              return;
            }
            // ensure_ready() logs the result
            slot->ensure_ready(preload_stop_);
          }
        });
  }

  // A new stream, or why it could not be made
  struct NewStream
  {
    std::unique_ptr<AudioStream> stream;
    std::string error;
  };

  // Make a stream that speaks text. Bad requests are rejected here, before a stream is made,
  // so that they do not affect other streams (for example, by cancelling them).
  NewStream make_tts_stream(
    const std::string & text, const audio2_stream_msgs::msg::TtsProvider & provider,
    uint8_t handle)
  {
    const std::string & name = provider.name;
    if (text.empty()) {
      return {nullptr, "TTS text cannot be empty"};
    }
    if (!name.empty() && !audio2_stream::TtsEngineRegistry::is_valid_name(name)) {
      return {nullptr, "Invalid TTS provider name: " + name};
    }
    auto slot = tts_engines_->find(name);
    if (!slot && name.empty()) {
      return {nullptr,
        "The TTS request names no provider, and there is no default provider: name one, or "
        "see the tts_default_provider parameter"};
    }
    if (!slot) {
      return {nullptr, "Unsupported TTS provider " + name};
    }
    auto tts_source = std::make_unique<TtsSource>(
      audio2_stream::TtsParams{text, provider.voice, provider.model, provider.format}, slot);

    StreamOptions options;
    options.description = std::string("tts request with text ") + text.substr(0, 20) + "...";
    options.queue_frames = queue_frames();
    options.handle = handle;
    return {std::make_unique<AudioStream>(
        std::move(tts_source), make_device_sink(), std::move(options)), ""};
  }

  // Make a stream that plays a sound file, once or in a loop
  NewStream make_file_stream(const std::string & path, bool loop, uint8_t handle)
  {
    if (path.empty()) {
      return {nullptr, "The path of the file to play cannot be empty"};
    }
    auto snd_file_source = std::make_unique<SndFileSource>(path);
    snd_file_source->loop_ = loop;

    StreamOptions options;
    options.description = std::string("Local playback of ") + path;
    options.queue_frames = queue_frames();
    options.handle = handle;
    return {std::make_unique<AudioStream>(
        std::move(snd_file_source), make_device_sink(), std::move(options)), ""};
  }

  void tts_request_callback(const audio2_stream_msgs::msg::TtsRequest::SharedPtr msg)
  {
    RCLCPP_INFO(rcl_logger, "Received TtsRequest message, text: %s",
            msg->text.c_str());
    auto made = make_tts_stream(msg->text, msg->provider, msg->handle);
    if (!made.stream) {
      RCLCPP_ERROR(rcl_logger, "%s", made.error.c_str());
      return;
    }
    admit_stream(std::move(made.stream));
  }

  void say_accepted(const std::shared_ptr<SayGoalHandle> goal)
  {
    const auto request = goal->get_goal();
    RCLCPP_INFO(rcl_logger, "Received say goal, text: %s", request->text.c_str());
    start_goal(make_tts_stream(request->text, request->provider, request->handle), goal);
  }

  void play_accepted(const std::shared_ptr<PlayGoalHandle> goal)
  {
    const auto request = goal->get_goal();
    RCLCPP_INFO(rcl_logger, "Received play goal: path=%s, loop=%d", request->path.c_str(),
      request->loop);
    start_goal(make_file_stream(request->path, request->loop, request->handle), goal);
  }

  // Admit the stream of a goal, which is settled once the stream ends (settle_goals())
  template<typename ActionT>
  void start_goal(
    NewStream made,
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal)
  {
    if (!made.stream) {
      RCLCPP_ERROR(rcl_logger, "%s", made.error.c_str());
      end_goal(goal, Say::Result::FAILED, made.error);
      return;
    }
    const UuidKey key = made.stream->uuid().uuid;
    goals_[key] = ActionGoal{goal, std::nullopt};
    std::string start_error;
    switch (admit_stream(std::move(made.stream), &start_error)) {
      case Admission::StartNow:
        publish_state(goal, Say::Feedback::PLAYING);
        break;
      case Admission::Enqueue:
        publish_state(goal, Say::Feedback::QUEUED);
        break;
      case Admission::Drop:
        goals_.erase(key);
        if (start_error.empty()) {
          end_goal(goal, Say::Result::IGNORED, "Ignored because other streams are playing");
        } else {
          end_goal(goal, Say::Result::FAILED, start_error);
        }
        break;
    }
  }

  // Stop the stream of a goal whose client asked to cancel it. The goal is settled once the
  // stream has finished.
  template<typename ActionT>
  rclcpp_action::CancelResponse cancel_goal(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal)
  {
    using GoalHandlePtr = std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>;
    for (auto & [key, entry] : goals_) {
      auto * handle = std::get_if<GoalHandlePtr>(&entry.handle);
      if (!handle || *handle != goal) {
        continue;
      }
      if (AudioStream * stream = find_active(key)) {
        RCLCPP_INFO(rcl_logger, "Cancelling stream <%s> on request", stream->description().c_str());
        stream->request_shutdown();
      }
      std::erase_if(pending_, [&key](const std::unique_ptr<AudioStream> & stream) {
          return stream->uuid().uuid == key;
      });
      refresh_mutes();
      return rclcpp_action::CancelResponse::ACCEPT;
    }
    return rclcpp_action::CancelResponse::REJECT;  // Already ended
  }

  // Record that the stream with the given UUID was stopped by another request, for its goal's
  // result, if it has a goal. The first reason is kept.
  void mark_goal_stopped(const UuidKey & key, uint8_t status, const std::string & message)
  {
    if (auto goal = goals_.find(key); goal != goals_.end() && !goal->second.ended_by) {
      goal->second.ended_by = std::make_pair(status, message);
    }
  }

  // End the goals whose streams have finished, or are gone without starting
  void settle_goals()
  {
    for (auto it = goals_.begin(); it != goals_.end(); ) {
      const UuidKey & key = it->first;
      AudioStream * active = find_active(key);
      if (find_pending(key) || (active && !active->finished())) {
        ++it;
        continue;
      }
      ActionGoal & entry = it->second;
      const bool canceling = std::visit([](const auto & goal) {return goal->is_canceling();},
          entry.handle);
      uint8_t status = Say::Result::DONE;
      std::string message;
      if (canceling) {
        status = Say::Result::CANCELED;
        message = "Cancelled on request";
      } else if (entry.ended_by) {
        std::tie(status, message) = *entry.ended_by;
      } else if (auto error = active ? active->error() : std::nullopt) {
        status = Say::Result::FAILED;
        message = *error;
      } else if (!active) {
        status = Say::Result::FAILED;
        message = "The stream was removed before it played";
      }
      std::visit([&](const auto & goal) {end_goal(goal, status, message);}, entry.handle);
      it = goals_.erase(it);
    }
  }

  // End every goal, as the node stops. Called from the destructor, so throws nothing.
  void end_all_goals() noexcept
  {
    try {
      for (auto & [key, entry] : goals_) {
        std::visit([](const auto & goal) {
            end_goal(goal, Say::Result::FAILED, "audio2_play_node is shutting down");
          }, entry.handle);
      }
    } catch (...) {
      // end_goal() handles the errors of sending a result; this is something unexpected, while
      // the node stops, so report it without the ROS logger
      std::fputs("audio2_play_node: cannot end the remaining action goals\n", stderr);
    }
    goals_.clear();
  }

  template<typename ActionT>
  static void publish_state(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal, uint8_t state)
  {
    auto feedback = std::make_shared<typename ActionT::Feedback>();
    feedback->state = state;
    goal->publish_feedback(feedback);
  }

  // Send the goal's result, with the action status that matches the result's status
  template<typename ActionT>
  static void end_goal(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal, uint8_t status,
    const std::string & message)
  {
    auto result = std::make_shared<typename ActionT::Result>();
    result->status = status;
    result->message = message;
    RCLCPP_INFO(rcl_logger, "Goal ended with status %u%s%s", status,
      message.empty() ? "" : ": ", message.c_str());
    try {
      if (status == ActionT::Result::DONE) {
        goal->succeed(result);
      } else if (status == ActionT::Result::CANCELED && goal->is_canceling()) {
        goal->canceled(result);
      } else {
        goal->abort(result);
      }
    } catch (const std::exception & e) {
      // For example, while the context shuts down
      RCLCPP_WARN(rcl_logger, "Cannot send the result of a goal: %s", e.what());
    }
  }

  void check_streams_callback()
  {
    settle_goals();
        // Clean up any streams that have completed shutdown, counting for diagnostics those
        // that failed and the audio they dropped
    std::erase_if(audio_streams_, [this](const std::unique_ptr<AudioStream> & stream) {
        if (!stream->finished()) {
          return false;
        }
        failed_streams_ += stream->error() ? 1 : 0;
        dropped_frames_ += stream->dropped_frames();
        return true;
    });
    // Drop backlogs and chunk times of streams that no longer exist
    std::erase_if(backlog_, [this](const auto & entry) {
        return !find_active(entry.first) && !find_pending(entry.first);
    });
    std::erase_if(last_chunk_times_, [this](const auto & entry) {
        return !find_active(entry.first) && !find_pending(entry.first);
    });

        // Start queued streams once all earlier streams have finished
    while (!pending_.empty() && !any_running()) {
      auto stream = std::move(pending_.front());
      pending_.pop_front();
      RCLCPP_INFO(rcl_logger, "Starting queued stream <%s>", stream->description().c_str());
      const UuidKey key = stream->uuid().uuid;
      if (auto error = start_stream(std::move(stream))) {
        mark_goal_stopped(key, Say::Result::FAILED, *error);
      } else if (auto goal = goals_.find(key); goal != goals_.end()) {
        std::visit([](const auto & handle) {publish_state(handle, Say::Feedback::PLAYING);},
          goal->second.handle);
      }
    }

    drain_backlogs();

    const auto now = SteadyClock::now();
    end_silent_chunk_streams(now);
    std::erase_if(dropped_uuids_, [&now](const auto & entry) {
        return seconds_between(entry.second, now) > DROPPED_UUID_TIMEOUT_S;
    });

    refresh_mutes();

        // Pre-open the playback device to reduce latency on first use.
    if (!preopened_proxy_) {
      auto device_name = get_parameter("device_name").as_string();
      auto proxy = make_default_device_proxy();
      auto preopen_result = proxy->preopen(device_name, AudioDirection::Playback);
      if (preopen_result.has_value()) {
        // Retried every timer tick, so only warn on the first failure
        if (!preopen_failed_) {
          RCLCPP_WARN(rcl_logger, "Cannot pre-open audio device for playback: %s",
            preopen_result->c_str());
        }
        preopen_failed_ = true;
        preopen_error_ = *preopen_result;
      } else {
        RCLCPP_INFO(rcl_logger, "Pre-opened audio device for playback: %s", device_name.c_str());
        preopened_proxy_ = std::move(proxy);
        preopen_failed_ = false;
      }
    }
  }

  // Playback's status, for /diagnostics. In the default callback group, like the other callbacks.
  void fill_diagnostics(std::vector<audio2_stream::NodeDiagnostics::Status> & statuses)
  {
    using audio2_stream::NodeDiagnostics;
    using Status = NodeDiagnostics::Status;
    const auto device_name = get_parameter("device_name").as_string();
    std::size_t playing = 0;
    uint64_t dropped = dropped_frames_;
    for (const auto & stream : audio_streams_) {
      playing += stream->finished() ? 0 : 1;
      dropped += stream->dropped_frames();
    }
    Status status = NodeDiagnostics::make("playback", Status::OK,
        playing > 0 ? "Playing" : "Idle");
    status.hardware_id = device_name;
    NodeDiagnostics::add(status, "device", device_name);
    NodeDiagnostics::add(status, "streams_playing", std::to_string(playing));
    NodeDiagnostics::add(status, "streams_queued", std::to_string(pending_.size()));
    NodeDiagnostics::add(status, "goals", std::to_string(goals_.size()));
    if (preopen_failed_) {
      NodeDiagnostics::raise(status, Status::ERROR, "cannot open the device: " + preopen_error_);
    }
    // Since the last report
    const uint64_t failed = failed_streams_ - failed_reported_;
    const uint64_t dropped_recently = dropped - dropped_reported_;
    failed_reported_ = failed_streams_;
    dropped_reported_ = dropped;
    NodeDiagnostics::add(status, "streams_failed", std::to_string(failed));
    NodeDiagnostics::add(status, "frames_dropped", std::to_string(dropped_recently));
    if (failed > 0) {
      NodeDiagnostics::raise(status, Status::WARN, "streams failed: see the log");
    }
    if (dropped_recently > 0) {
      NodeDiagnostics::raise(status, Status::WARN, "audio dropped: a stream's queue was full");
    }
    statuses.push_back(std::move(status));
  }

  void stop_streams_callback()
  {
    end_all_goals();
    pending_.clear();
    backlog_.clear();
    last_chunk_times_.clear();
    for (auto & stream : audio_streams_) {
      stream->shutdown();
    }
    audio_streams_.clear();
  }

  void audio_chunk_callback(const audio2_stream_msgs::msg::AudioChunk::SharedPtr msg)
  {
    RCLCPP_DEBUG(audio2_stream::logging::frames(), "Received chunk %u of %zu bytes",
      msg->stream.sequence, msg->data.size());
    audio2_stream::ChunkEvent chunk;
    if (auto err = audio2_stream::decode_chunk(*msg, chunk)) {
      RCLCPP_ERROR(rcl_logger, "Cannot play audio chunk %u of <%s>: %s", msg->stream.sequence,
        msg->stream.description.c_str(), err->c_str());
      return;
    }
    handle_chunk(std::move(chunk));
  }

  // Play a chunk of a stream that is fed chunk by chunk: start a stream for it, or add it to
  // the stream it belongs to
  void handle_chunk(audio2_stream::ChunkEvent chunk)
  {
    const UuidKey key = chunk.stream_id;
    const bool eos = chunk.end;

        // Discard chunks of ignored or cancelled streams
    if (auto dropped = dropped_uuids_.find(key); dropped != dropped_uuids_.end()) {
      if (eos) {
        dropped_uuids_.erase(dropped);
      } else {
        dropped->second = SteadyClock::now();
      }
      return;
    }

    // Track when each live chunk stream last received a chunk; once its end-of-stream has
    // arrived it no longer needs a timeout
    if (eos) {
      last_chunk_times_.erase(key);
    } else {
      last_chunk_times_[key] = SteadyClock::now();
    }

        // Hold chunks of a queued stream until it starts
    if (find_pending(key)) {
      backlog_[key].push_back(std::move(chunk));
      return;
    }

    if (AudioStream * audio_stream_raw = find_active(key)) {
          // Keep chunks in order behind any backlog still being fed to the stream
      if (auto backlog = backlog_.find(key);
        backlog != backlog_.end() && !backlog->second.empty())
      {
        backlog->second.push_back(std::move(chunk));
        return;
      }
      audio_stream_raw->feed_chunk(chunk);
      return;
    }

    if (eos) {
      // End of a stream that is not playing; nothing to do
      return;
    }

        // The device is opened in the format of the stream's first chunk
    const int samplerate = chunk.audio.samplerate;
    const int channels = chunk.audio.channels;

        // Use pre-opened device proxy if possible. The device is opened by the sink.
    std::unique_ptr<DeviceSink> device_sink = make_device_sink();
        // The stream has no source to negotiate with, so restrict the sink to the format
        // of the incoming audio. Otherwise the device opens at the sink's preferred rate
        // and channel count, and the audio plays at the wrong speed and pitch.
    device_sink->config_ranges_->samplerate_values = {samplerate};
    device_sink->config_ranges_->channel_values = {channels};
    RCLCPP_INFO(rcl_logger, "New audio stream: %d Hz, %d channels, handle %u",
      samplerate, channels, chunk.handle);
    StreamOptions options;
    options.description = std::string("Stream for topic callback: ") + chunk.description;
    options.queue_frames = queue_frames();
    options.uuid = unique_identifier_msgs::msg::UUID();
    options.uuid->uuid = key;
    options.handle = chunk.handle;
    auto audio_stream = std::make_unique<AudioStream>(
      nullptr, std::move(device_sink), std::move(options));

    switch (admit_stream(std::move(audio_stream))) {
      case Admission::StartNow:
        if (AudioStream * started = find_active(key)) {
          started->feed_chunk(chunk);
        }
        break;
      case Admission::Enqueue:
        backlog_[key].push_back(std::move(chunk));
        break;
      case Admission::Drop:
        dropped_uuids_[key] = SteadyClock::now();
        break;
    }
  }

  void play_file_local_callback(const audio2_stream_msgs::msg::PlayFile::SharedPtr msg)
  {
    using audio2_stream_msgs::msg::PlayFile;
    RCLCPP_INFO(rcl_logger, "Received PlayFile message for local: path=%s, play_type=%d",
            msg->path.c_str(), msg->play_type);

    if (msg->play_type == PlayFile::PLAY_STOP) {
      stop_file(msg->path);
      return;
    }
    if (msg->play_type != PlayFile::PLAY_ONCE && msg->play_type != PlayFile::PLAY_LOOP) {
      RCLCPP_WARN(rcl_logger, "Unknown play_type %d for <%s>, playing it once",
        msg->play_type, msg->path.c_str());
    }

    auto made = make_file_stream(msg->path, msg->play_type == PlayFile::PLAY_LOOP, msg->handle);
    if (!made.stream) {
      RCLCPP_ERROR(rcl_logger, "%s", made.error.c_str());
      return;
    }
    admit_stream(std::move(made.stream));
  }

  // Stop the active and queued streams playing the file at path. Audio already queued for
  // the device still plays out.
  void stop_file(const std::string & path)
  {
    auto plays_file = [&path](const std::unique_ptr<AudioStream> & stream) {
        return stream->file_path() == path;
      };
    std::size_t stopped = 0;
    const std::string reason = "Stopped by a PLAY_STOP request for the file";
    for (auto & stream : audio_streams_) {
      if (plays_file(stream) && !stream->stopping()) {
        mark_goal_stopped(stream->uuid().uuid, Say::Result::STOPPED, reason);
        stream->request_shutdown();
        ++stopped;
      }
    }
    for (auto & stream : pending_) {
      if (plays_file(stream)) {
        mark_goal_stopped(stream->uuid().uuid, Say::Result::STOPPED, reason);
      }
    }
    stopped += std::erase_if(pending_, plays_file);
    if (stopped == 0) {
      RCLCPP_WARN(rcl_logger, "No stream is playing <%s> to stop", path.c_str());
      return;
    }
    RCLCPP_INFO(rcl_logger, "Stopped %zu streams playing <%s>", stopped, path.c_str());
    refresh_mutes();
  }

  // Apply the stream's handle (StreamHeader::HANDLE_*): start it, queue it, or drop it,
  // cancelling the other streams first for HANDLE_CANCEL. Returns what was done. If the stream
  // was to start now but could not, returns Drop, with the reason in start_error if given.
  Admission admit_stream(
    std::unique_ptr<AudioStream> audio_stream,
    std::string * start_error = nullptr)
  {
    const bool others_exist = any_running() || !pending_.empty();
    auto decision = decide_handle(audio_stream->handle(), others_exist);
    if (decision.unknown_handle) {
      RCLCPP_WARN(rcl_logger, "Unknown stream handle %u for <%s>, mixing with other streams",
        audio_stream->handle(), audio_stream->description().c_str());
    }

    if (decision.cancel_others) {
      RCLCPP_INFO(rcl_logger, "Stream <%s> cancels %zu active and %zu queued streams",
        audio_stream->description().c_str(), audio_streams_.size(), pending_.size());
      const auto now = SteadyClock::now();
      const std::string reason = "Cancelled by stream <" + audio_stream->description() +
        "> (HANDLE_CANCEL)";
      for (auto & stream : audio_streams_) {
        if (!stream->stopping()) {
          mark_goal_stopped(stream->uuid().uuid, Say::Result::STOPPED, reason);
        }
        if (!stream->has_source()) {
          // A chunk stream: discard its remaining chunks
          dropped_uuids_[stream->uuid().uuid] = now;
        }
        stream->request_shutdown();
      }
      for (auto & stream : pending_) {
        mark_goal_stopped(stream->uuid().uuid, Say::Result::STOPPED, reason);
        if (!stream->has_source()) {
          dropped_uuids_[stream->uuid().uuid] = now;
        }
      }
      pending_.clear();
      backlog_.clear();
    }

    Admission admission = decision.admission;
    switch (admission) {
      case Admission::StartNow:
        RCLCPP_INFO(rcl_logger, "Starting stream <%s> with handle %u",
          audio_stream->description().c_str(), audio_stream->handle());
        if (auto error = start_stream(std::move(audio_stream))) {
          if (start_error) {
            *start_error = *error;
          }
          admission = Admission::Drop;
        }
        break;
      case Admission::Enqueue:
        RCLCPP_INFO(rcl_logger, "Queueing stream <%s> behind %zu active and %zu queued streams",
          audio_stream->description().c_str(), audio_streams_.size(), pending_.size());
        pending_.push_back(std::move(audio_stream));
        break;
      case Admission::Drop:
        RCLCPP_INFO(rcl_logger, "Ignoring stream <%s> because other streams are playing",
          audio_stream->description().c_str());
        break;
    }
    refresh_mutes();
    return admission;
  }

  // Start a stream and add it to the active streams. Returns why, if it could not start.
  std::optional<std::string> start_stream(std::unique_ptr<AudioStream> audio_stream)
  {
    auto start_result = audio_stream->start();
    if (start_result.has_value()) {
      RCLCPP_ERROR(rcl_logger, "Cannot start audio stream: %s", start_result->c_str());
      backlog_.erase(audio_stream->uuid().uuid);
      return "Cannot start audio stream: " + *start_result;
    }
    audio_streams_.push_back(std::move(audio_stream));
    return std::nullopt;
  }

  // Feed buffered chunks to started streams, as fast as their audio queues have room.
  void drain_backlogs()
  {
    for (auto & [key, chunks] : backlog_) {
      AudioStream * stream = find_active(key);
      if (!stream) {
        continue;  // Still queued
      }
      while (!chunks.empty() && !stream->stopping() &&
        stream->queue_room() > BACKLOG_QUEUE_MARGIN)
      {
        stream->feed_chunk(chunks.front());
        chunks.pop_front();
      }
    }
  }

  // End started chunk streams whose chunks stopped arriving without an end-of-stream chunk.
  // Their queued audio still plays out; any chunks arriving later are discarded.
  void end_silent_chunk_streams(SteadyClock::time_point now)
  {
    for (auto & stream : audio_streams_) {
      if (stream->has_source() || stream->stopping()) {
        continue;  // Not a chunk stream, or already stopping
      }
      const UuidKey & key = stream->uuid().uuid;
      auto last = last_chunk_times_.find(key);
      if (last == last_chunk_times_.end() ||
        seconds_between(last->second, now) <= CHUNK_STREAM_TIMEOUT_S)
      {
        continue;  // End-of-stream already received, or still receiving
      }
      if (auto backlog = backlog_.find(key);
        backlog != backlog_.end() && !backlog->second.empty())
      {
        continue;  // Buffered chunks are still being fed to it
      }
      RCLCPP_WARN(rcl_logger,
        "No audio chunk for %.1f s on stream <%s>, ending it without end-of-stream",
        CHUNK_STREAM_TIMEOUT_S, stream->description().c_str());
      stream->end_stream();
      last_chunk_times_.erase(last);
      dropped_uuids_[key] = now;
    }
  }

  void refresh_mutes()
  {
    std::vector<AudioStream *> streams;
    streams.reserve(audio_streams_.size());
    for (auto & stream : audio_streams_) {
      streams.push_back(stream.get());
    }
    update_mutes(streams);
  }

  // Whether any started stream is still playing (not finished or stopping)
  bool any_running()
  {
    for (auto & stream : audio_streams_) {
      if (!stream->stopping() && !stream->finished()) {
        return true;
      }
    }
    return false;
  }

  // Active (started) stream with the given UUID, or nullptr
  AudioStream * find_active(const UuidKey & key)
  {
    for (auto & stream : audio_streams_) {
      if (stream->uuid().uuid == key) {
        return stream.get();
      }
    }
    return nullptr;
  }

  // Queued stream with the given UUID, or nullptr
  AudioStream * find_pending(const UuidKey & key)
  {
    for (auto & stream : pending_) {
      if (stream->uuid().uuid == key) {
        return stream.get();
      }
    }
    return nullptr;
  }

  // Frames per chunk of new streams
  std::size_t queue_frames()
  {
    return static_cast<std::size_t>(get_parameter("stream_queue_frames").as_int());
  }

  // A sink for the playback device, using the pre-opened device if possible
  std::unique_ptr<DeviceSink> make_device_sink()
  {
    const auto device_name = get_parameter("device_name").as_string();
    auto device_sink = std::make_unique<DeviceSink>(device_name, get_device_proxy(device_name));
    device_sink->period_ms_ = get_parameter("device_period_ms").as_double();
    device_sink->buffer_periods_ =
      static_cast<int>(get_parameter("device_buffer_periods").as_int());
    if (echo_reference_) {
      device_sink->set_echo_reference(echo_reference_);
    }
    return device_sink;
  }

  // Get a device proxy for playback, preferring the pre-opened one.
  std::unique_ptr<IAudioDeviceProxy> get_device_proxy(const std::string & device_name)
  {
    if (preopened_proxy_ && preopened_proxy_->device_name() == device_name) {
      RCLCPP_DEBUG(rcl_logger, "Using pre-opened audio device %s", device_name.c_str());
      return std::move(preopened_proxy_);
    }
    auto proxy = make_default_device_proxy();
    auto preopen_result = proxy->preopen(device_name, AudioDirection::Playback);
    if (preopen_result.has_value()) {
      RCLCPP_WARN(rcl_logger, "Cannot pre-open audio device for playback: %s",
        preopen_result->c_str());
      // A fresh proxy without the pre-open error; the sink reports any error when it opens
      proxy = make_default_device_proxy();
    }
    return proxy;
  }

private:
  // Declared before the streams so it is destroyed after them. Streams also hold the engines
  // they use, so engines outlive the streams regardless.
  std::unique_ptr<audio2_stream::TtsEngineRegistry> tts_engines_;
  std::atomic<bool> preload_stop_{false};
  std::unique_ptr<std::jthread> preload_thread_;
  rclcpp::Subscription<audio2_stream_msgs::msg::PlayFile>::SharedPtr play_file_local_subscriber_;
  rclcpp::Subscription<audio2_stream_msgs::msg::AudioChunk>::SharedPtr chunk_subscriber_;
  rclcpp::Subscription<audio2_stream_msgs::msg::TtsRequest>::SharedPtr tts_request_subscriber_;
  rclcpp_action::Server<Say>::SharedPtr say_server_;
  rclcpp_action::Server<Play>::SharedPtr play_server_;
  // A goal of the say or play action, with the stream that plays it
  struct ActionGoal
  {
    std::variant<std::shared_ptr<SayGoalHandle>, std::shared_ptr<PlayGoalHandle>> handle;
    // Result status and message, when the stream was stopped by another request, or failed
    // to start
    std::optional<std::pair<uint8_t, std::string>> ended_by;
  };
  // Goals by the UUID of their stream (active or pending) until it ends
  std::map<UuidKey, ActionGoal> goals_;
  // Started streams, oldest first
  std::vector<std::unique_ptr<AudioStream>> audio_streams_;
  // Streams with HANDLE_QUEUE waiting for the active streams to finish, oldest first
  std::deque<std::unique_ptr<AudioStream>> pending_;
  // Chunks received for queued chunk streams, or not yet fed to a started one
  std::map<UuidKey, std::deque<audio2_stream::ChunkEvent>> backlog_;
  // UUIDs of ignored or cancelled chunk streams, with the time their last chunk arrived
  std::map<UuidKey, SteadyClock::time_point> dropped_uuids_;
  // Arrival time of the latest chunk of each chunk stream still awaiting its end-of-stream
  std::map<UuidKey, SteadyClock::time_point> last_chunk_times_;
  // QoS of the audio chunk topics (chunk_qos_* parameters)
  rclcpp::QoS chunk_qos_{1};
  audio2_stream::logging::LogFramesCallbackHandle::SharedPtr log_frames_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<IAudioDeviceProxy> preopened_proxy_;
  bool preopen_failed_ = false;
  std::string preopen_error_;
  // For diagnostics: streams that ended with an error, and frames dropped by streams that have
  // ended, since the node started; and the totals (with live streams' frames) last reported
  uint64_t failed_streams_ = 0;
  uint64_t dropped_frames_ = 0;
  uint64_t failed_reported_ = 0;
  uint64_t dropped_reported_ = 0;
  std::unique_ptr<audio2_stream::NodeDiagnostics> diagnostics_;
  // Played audio goes here too, for echo cancellation, if set
  std::shared_ptr<audio2_stream::EchoReference> echo_reference_;
  rclcpp::OnShutdownCallbackHandle shutdown_callback_;
};

#endif  // NODES__AUDIO2_PLAY_NODE_HPP_
