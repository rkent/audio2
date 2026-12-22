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

// The audio2_capture_node node, shared by the audio2_capture_node and audio2_node executables
#ifndef NODES__AUDIO2_CAPTURE_NODE_HPP_
#define NODES__AUDIO2_CAPTURE_NODE_HPP_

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
#include <chrono>
#include <mutex>
#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/ChunkSink.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/logging.hpp"
#include "audio2_stream/EchoReference.hpp"
#include "boost/lockfree/spsc_queue.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "nodes/node_diagnostics.hpp"
#include "nodes/node_transport.hpp"
#include "std_srvs/srv/trigger.hpp"

class Audio2CaptureNode : public rclcpp::Node {
public:
  static inline const rclcpp::Logger rcl_logger = rclcpp::get_logger("audio2_capture");
  using Clock = std::chrono::steady_clock;
  // Capture that could not start, or that stopped by itself (such as when its device was
  // unplugged), is tried again this often until it starts or ~/stop_capture is called
  static constexpr std::chrono::seconds RETRY_INTERVAL{2};

  // with_echo_reference: make an echo reference (see echo_reference()) for a play node in the
  // same process, and cancel the echo of what it plays from the captured audio
  explicit Audio2CaptureNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    bool with_echo_reference = false)
  : Node("audio2_capture_node", options)
  {
        // Parameters

    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Audio device name for capture";
    param_desc.additional_constraints =
      "An ALSA device name on Linux; on Windows \"default\", or part of a device's name or its ID.";
    param_desc.read_only = false;
    this->declare_parameter<std::string>("device_name", DEFAULT_DEVICE_NAME, param_desc);

    param_desc.description = "Number of audio channels for capture";
    param_desc.additional_constraints = "Must be a positive integer (typically 1 or 2).";
    param_desc.read_only = false;
    this->declare_parameter<int>("channels", DEFAULT_CHANNELS, param_desc);

    param_desc.description = "Sample rate for audio capture";
    param_desc.additional_constraints = "Must be a positive integer (e.g., 44100, 48000).";
    param_desc.read_only = false;
    this->declare_parameter<int>("samplerate", DEFAULT_SAMPLERATE, param_desc);

    param_desc.description = "Number of frames per audio chunk in the stream";
    param_desc.additional_constraints = "Must be a positive integer.";
    param_desc.read_only = false;
    this->declare_parameter<int>("stream_queue_frames", STREAM_QUEUE_FRAMES, param_desc);

    param_desc.description = "Period of the capture device, in milliseconds";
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

    param_desc.description = "Buffer of the capture device, in periods";
    param_desc.additional_constraints = "From 2 to 32. Longer buffers resist underruns but add "
      "latency.";
    param_desc.read_only = false;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].from_value = 2;
    param_desc.integer_range[0].to_value = 32;
    param_desc.integer_range[0].step = 1;
    this->declare_parameter<int>("device_buffer_periods", DEVICE_BUFFER_PERIODS, param_desc);
    param_desc.integer_range.clear();

    param_desc.description = "Topic name for publishing captured audio chunks";
    param_desc.additional_constraints =
      "Must be a valid ROS topic name. Captured audio goes to capture_audio_chunks; the play "
      "node plays play_audio_chunks.";
    param_desc.read_only = false;
    this->declare_parameter<std::string>("audio_topic", "capture_audio_chunks", param_desc);

    param_desc.description = "How players handle the captured stream relative to other streams";
    param_desc.additional_constraints =
      "A StreamHeader HANDLE_* value: 0 = mix, 1 = mute others, 2 = queue, 3 = cancel others, "
      "4 = ignore if others are playing.";
    param_desc.read_only = false;
    this->declare_parameter<int>("handle", 0, param_desc);

    param_desc.description = "Auto-start capturing on node initialization";
    param_desc.additional_constraints =
      "Boolean value (true/false). If false, call the ~/start_capture service to start.";
    param_desc.read_only = false;
    this->declare_parameter<bool>("auto_start", true, param_desc);

    param_desc.description = "Cancel the echo of audio played by this process";
    param_desc.additional_constraints =
      "Boolean value (true/false). Only audio2_node, which also plays audio, can cancel echo.";
    param_desc.read_only = true;
    this->declare_parameter<bool>("echo_cancel", with_echo_reference, param_desc);

    param_desc.description = "Length of the echo that echo cancellation removes, in milliseconds";
    param_desc.additional_constraints =
      "Must be a positive integer. Longer handles more reverberant rooms and worse alignment, "
      "but adapts more slowly and uses more CPU.";
    param_desc.read_only = true;
    this->declare_parameter<int>("echo_tail_ms", 200, param_desc);

    param_desc.description =
      "How much later than the device reports the played audio reaches the microphone, in ms";
    param_desc.additional_constraints =
      "Usually 0. Must not exceed the real extra delay; negative if the device reports too much.";
    param_desc.read_only = true;
    this->declare_parameter<double>("echo_delay_ms", 0.0, param_desc);

    param_desc.description = "Suppress stationary noise in the captured audio";
    param_desc.additional_constraints = "Boolean value (true/false). Needs echo_cancel.";
    param_desc.read_only = true;
    this->declare_parameter<bool>("noise_suppress", false, param_desc);

    param_desc.description = "Topic for the captured audio before echo cancellation";
    param_desc.additional_constraints =
      "Empty for none. Published only with echo cancellation, in step with audio_topic, to "
      "compare the two.";
    param_desc.read_only = true;
    this->declare_parameter<std::string>("raw_audio_topic", "", param_desc);

    param_desc.description = "Topic for the echo reference, as given to the echo canceller";
    param_desc.additional_constraints =
      "Empty for none. For checking echo cancellation: mono, aligned with audio_topic and "
      "raw_audio_topic. Its echo should appear in the raw audio up to echo_tail_ms later.";
    param_desc.read_only = true;
    this->declare_parameter<std::string>("reference_audio_topic", "", param_desc);

    audio2_stream::declare_chunk_encoding_parameter(*this);
    audio2_stream::declare_chunk_qos_parameters(*this);
    transport_ = audio2_stream::node_transport(*this);
    {
      rcl_interfaces::msg::ParameterDescriptor frame_desc;
      frame_desc.description =
        "Frame of the microphone, for the header.frame_id of the chunks published";
      frame_desc.additional_constraints = "Empty for none.";
      frame_desc.read_only = true;
      frame_id_ = this->declare_parameter<std::string>("frame_id", "", frame_desc);
    }

    log_frames_callback_ = audio2_stream::logging::declare_log_frames_parameter(*this);

    if (get_parameter("echo_cancel").as_bool()) {
      if (with_echo_reference) {
        echo_reference_ = std::make_shared<audio2_stream::EchoReference>(
          static_cast<int>(get_parameter("samplerate").as_int()));
      } else {
        RCLCPP_WARN(rcl_logger,
          "echo_cancel needs the audio played in the same process: use audio2_node. "
          "Capturing without echo cancellation.");
      }
    }

        // Register shutdown callback, removed again when the node is destroyed
    shutdown_callback_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {
        this->stop_streams_callback();
            });

        // Timer to check and clean up finished streams, and to retry capture
    timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&Audio2CaptureNode::check_streams_callback, this));

    diagnostics_ = std::make_unique<audio2_stream::NodeDiagnostics>(*this,
        [this](std::vector<audio2_stream::NodeDiagnostics::Status> & statuses) {
          fill_diagnostics(statuses);
        });

    start_service_ = create_service<std_srvs::srv::Trigger>("~/start_capture",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          start_capture_callback(*response);
        });
    stop_service_ = create_service<std_srvs::srv::Trigger>("~/stop_capture",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          stop_capture_callback(*response);
        });

        // Auto-start if configured
    if (get_parameter("auto_start").as_bool()) {
      std::lock_guard<std::mutex> lock(streams_mutex_);
      capture_wanted_ = true;
      try_start_capture();
    }

    RCLCPP_INFO(rcl_logger, "Audio2CaptureNode initialized.");
  }

  ~Audio2CaptureNode() override
  {
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_callback_);
    stop_streams_callback();
  }

  // The reference that a play node in the same process adds its audio to, or nullptr if echo
  // cancellation is off
  std::shared_ptr<audio2_stream::EchoReference> echo_reference() const
  {
    return echo_reference_;
  }

  // Whether the node is capturing
  bool capturing()
  {
    std::lock_guard<std::mutex> lock(streams_mutex_);
    return capture_stream_ != nullptr;
  }

  void check_streams_callback()
  {
    std::lock_guard<std::mutex> lock(streams_mutex_);
    // Capture that ended without being stopped: its device failed, or publishing failed
    if (capture_stream_ &&
      (capture_stream_->source_done() || capture_stream_->sink_done()) &&
      !capture_stream_->stopping())
    {
      RCLCPP_ERROR(rcl_logger, "Audio capture from %s stopped unexpectedly; trying to start it "
        "again every %lld s", capture_device().c_str(),
        static_cast<long long>(RETRY_INTERVAL.count()));
      const auto error = capture_stream_->error();
      last_failure_ = "capture stopped unexpectedly" + (error ? ": " + *error : std::string());
      stop_streams();
      retry_at_ = Clock::now() + RETRY_INTERVAL;
      ++failures_;
    }
    std::erase_if(audio_streams_, [](const std::unique_ptr<AudioStream> & stream) {
        return stream->finished();
        });
    if (capture_wanted_ && !capture_stream_ && Clock::now() >= retry_at_) {
      try_start_capture();
    }
  }

  // At shutdown: stop capturing, and do not start again
  void stop_streams_callback()
  {
    std::lock_guard<std::mutex> lock(streams_mutex_);
    capture_wanted_ = false;
    stop_streams();
  }

  void start_capture_callback(std_srvs::srv::Trigger::Response & response)
  {
    std::lock_guard<std::mutex> lock(streams_mutex_);
    capture_wanted_ = true;
    if (capture_stream_) {
      response.success = true;
      response.message = "Already capturing";
      return;
    }
    failures_ = 0;
    if (auto error = try_start_capture()) {
      response.success = false;
      response.message = *error + "; trying again every " +
        std::to_string(RETRY_INTERVAL.count()) + " s until ~/stop_capture is called";
      return;
    }
    response.success = true;
    response.message = "Capture started";
  }

  void stop_capture_callback(std_srvs::srv::Trigger::Response & response)
  {
    std::lock_guard<std::mutex> lock(streams_mutex_);
    const bool was_capturing = capture_stream_ != nullptr;
    capture_wanted_ = false;
    stop_streams();
    RCLCPP_INFO(rcl_logger, "Audio capture stopped by service call");
    response.success = true;
    response.message = was_capturing ? "Capture stopped" : "Not capturing";
  }

private:
  // The capture's status, for /diagnostics
  void fill_diagnostics(std::vector<audio2_stream::NodeDiagnostics::Status> & statuses)
  {
    using audio2_stream::NodeDiagnostics;
    using Status = NodeDiagnostics::Status;
    std::lock_guard<std::mutex> lock(streams_mutex_);
    Status status;
    if (capture_stream_) {
      status = NodeDiagnostics::make("capture", Status::OK, "Capturing");
    } else if (capture_wanted_) {
      status = NodeDiagnostics::make("capture", Status::ERROR, "Cannot capture: " +
          last_failure_);
    } else {
      status = NodeDiagnostics::make("capture", Status::OK, "Not capturing");
    }
    status.hardware_id = capture_device();
    NodeDiagnostics::add(status, "device", capture_device());
    NodeDiagnostics::add(status, "topic", get_parameter("audio_topic").as_string());
    if (capture_stream_) {
      NodeDiagnostics::add(status, "sample_rate", std::to_string(capture_stream_->samplerate()));
      NodeDiagnostics::add(status, "channels", std::to_string(capture_stream_->channels()));
    }
    // Frames the streams dropped since the last report, their queues being full. A restart
    // replaces the streams, and their counts start again.
    uint64_t dropped = 0;
    for (const auto & stream : audio_streams_) {
      dropped += stream->dropped_frames();
    }
    const uint64_t recent = dropped >= dropped_reported_ ? dropped - dropped_reported_ : dropped;
    dropped_reported_ = dropped;
    NodeDiagnostics::add(status, "frames_dropped", std::to_string(recent));
    if (recent > 0) {
      NodeDiagnostics::raise(status, Status::WARN, "audio dropped: its queue was full");
    }
    NodeDiagnostics::add(status, "failed_starts", std::to_string(failures_));
    statuses.push_back(std::move(status));
  }

  std::string capture_device()
  {
    return get_parameter("device_name").as_string();
  }

  // Stop and remove all streams. Called with streams_mutex_ held.
  void stop_streams()
  {
    RCLCPP_DEBUG(rcl_logger, "Stopping %zu audio streams", audio_streams_.size());
    for (auto & stream : audio_streams_) {
      stream->shutdown();
    }
    audio_streams_.clear();
    capture_stream_ = nullptr;
  }

  // Start capture, or schedule another try if it cannot start. The first failure in a row is
  // logged as an error, later ones only at debug level, so a missing device does not flood the
  // log. Called with streams_mutex_ held. Returns why capture could not start.
  std::optional<std::string> try_start_capture()
  {
    auto error = start_capture();
    if (!error) {
      if (failures_ > 0) {
        RCLCPP_INFO(rcl_logger, "Audio capture from %s started again",
          capture_device().c_str());
      }
      failures_ = 0;
      return std::nullopt;
    }
    if (failures_ == 0) {
      RCLCPP_ERROR(rcl_logger, "%s; trying again every %lld s", error->c_str(),
        static_cast<long long>(RETRY_INTERVAL.count()));
    } else {
      RCLCPP_DEBUG(rcl_logger, "%s", error->c_str());
    }
    ++failures_;
    last_failure_ = *error;
    retry_at_ = Clock::now() + RETRY_INTERVAL;
    return error;
  }

  // Start capturing. Called with streams_mutex_ held. Returns why capture could not start.
  std::optional<std::string> start_capture()
  {
    int channels = get_parameter("channels").as_int();
    int samplerate = get_parameter("samplerate").as_int();
    std::string audio_topic = get_parameter("audio_topic").as_string();

    RCLCPP_DEBUG(rcl_logger, "Starting audio capture: channels=%d, samplerate=%d, topic=%s",
            channels, samplerate, audio_topic.c_str());

        // Create the DeviceSource for capturing audio, using the platform's default backend
    std::unique_ptr<DeviceSource> device_source = std::make_unique<DeviceSource>(
            get_parameter("device_name").as_string(),
            nullptr
    );
        // Capture with the requested parameters
    device_source->config_ranges_->samplerate_values = {samplerate};
    device_source->config_ranges_->channel_values = {channels};
    device_source->period_ms_ = get_parameter("device_period_ms").as_double();
    device_source->buffer_periods_ =
      static_cast<int>(get_parameter("device_buffer_periods").as_int());
    DeviceSource * device_source_raw = device_source.get();  // still used after the move below
    if (echo_reference_) {
      audio2_stream::EchoCanceller::Options options;
      options.samplerate = samplerate;
      options.channels = channels;
      options.tail_ms = static_cast<int>(get_parameter("echo_tail_ms").as_int());
      options.noise_suppress = get_parameter("noise_suppress").as_bool();
      auto echo_result = device_source->set_echo_canceller(echo_reference_, options,
          get_parameter("echo_delay_ms").as_double());
      if (echo_result.has_value()) {
        RCLCPP_ERROR(rcl_logger, "Cannot cancel echo, capturing without it: %s",
          echo_result->c_str());
      } else {
        RCLCPP_INFO(rcl_logger, "Echo cancellation on: tail %d ms, noise suppression %s",
          options.tail_ms, options.noise_suppress ? "on" : "off");
      }
    }

        // The sink that sends the captured audio
    std::unique_ptr<audio2_stream::ChunkSink> chunk_sink;
    if (auto err = make_chunk_sink(audio_topic,
        std::string("Audio capture from ") + get_parameter("device_name").as_string(), chunk_sink))
    {
      return err;
    }

        // Create the AudioStream to connect source and sink
    auto audio_stream = std::make_unique<AudioStream>(
            std::move(device_source),
            std::move(chunk_sink),
            std::string("Audio capture stream on ") + audio_topic,
            get_parameter("stream_queue_frames").as_int()
    );

    auto open_result = device_source_raw->open(AudioDirection::Capture, audio_stream.get());
    if (open_result.has_value()) {
      return "Cannot open audio device for capture: " + *open_result;
    }

    // Copies for comparison and diagnosis, if asked for: the microphone before echo
    // cancellation, and the echo reference given to the canceller
    std::vector<std::unique_ptr<AudioStream>> copy_streams;
    const std::string raw_topic = get_parameter("raw_audio_topic").as_string();
    const std::string reference_topic = get_parameter("reference_audio_topic").as_string();
    if ((!raw_topic.empty() || !reference_topic.empty()) &&
      !device_source_raw->echo_cancelling())
    {
      RCLCPP_WARN(rcl_logger, "raw_audio_topic or reference_audio_topic is set but echo "
        "cancellation is off, so they are not published");
    } else {
      if (!raw_topic.empty()) {
        if (auto stream = make_copy_stream(raw_topic, samplerate, channels,
            "Audio capture before echo cancellation from "))
        {
          device_source_raw->set_raw_output(stream.get());
          copy_streams.push_back(std::move(stream));
          RCLCPP_INFO(rcl_logger, "Publishing audio before echo cancellation on topic '%s'",
            raw_topic.c_str());
        }
      }
      if (!reference_topic.empty()) {
        if (auto stream = make_copy_stream(reference_topic, samplerate, 1,
            "Echo reference for audio capture from "))
        {
          device_source_raw->set_reference_output(stream.get());
          copy_streams.push_back(std::move(stream));
          RCLCPP_INFO(rcl_logger, "Publishing the echo reference on topic '%s'",
            reference_topic.c_str());
        }
      }
    }

    auto start_result = audio_stream->start();
    if (start_result.has_value()) {
      for (auto & stream : copy_streams) {
        stream->shutdown();
      }
      return "Cannot start audio stream: " + *start_result;
    }
    // The capture stream first, so stopping it (which ends the copies) comes first
    capture_stream_ = audio_stream.get();
    audio_streams_.push_back(std::move(audio_stream));
    for (auto & stream : copy_streams) {
      audio_streams_.push_back(std::move(stream));
    }

    RCLCPP_INFO(rcl_logger, "Audio capture started on topic '%s'", audio_topic.c_str());
    return std::nullopt;
  }

  // A started stream that publishes audio queued to it (by DeviceSource::set_raw_output() or
  // set_reference_output()) on topic, described as description and the device name, or nullptr
  // if it cannot start
  std::unique_ptr<AudioStream> make_copy_stream(
    const std::string & topic, int samplerate,
    int channels, const std::string & description)
  {
    std::unique_ptr<audio2_stream::ChunkSink> sink;
    if (auto err = make_chunk_sink(topic, description + get_parameter("device_name").as_string(),
        sink))
    {
      RCLCPP_ERROR(rcl_logger, "%s", err->c_str());
      return nullptr;
    }
    // No source to negotiate with: the stream has the capture's format
    sink->config_ranges_->samplerate_values = {samplerate};
    sink->config_ranges_->channel_values = {channels};
    auto stream = std::make_unique<AudioStream>(nullptr, std::move(sink),
        "Copy of audio capture on " + topic,
        get_parameter("stream_queue_frames").as_int());
    // A ChunkSink uses the stream's format but, unlike a device, does not fix it itself
    auto result = stream->fix_parms();
    if (!result) {
      result = stream->start();
    }
    if (result) {
      RCLCPP_ERROR(rcl_logger, "Cannot start the stream for topic %s: %s", topic.c_str(),
        result->c_str());
      return nullptr;
    }
    return stream;
  }
  // A sink that sends its stream's audio to topic, as description. Returns an error message,
  // leaving sink unset, if the transport cannot send to it.
  std::optional<std::string> make_chunk_sink(
    const std::string & topic, const std::string & description,
    std::unique_ptr<audio2_stream::ChunkSink> & sink)
  {
    std::unique_ptr<audio2_stream::ChunkWriter> writer;
    if (auto err = transport_->open_writer(topic, writer)) {
      return "Cannot send audio to " + topic + ": " + *err;
    }
    audio2_stream::ChunkSink::Options options;
    options.description = description;
    options.handle = static_cast<uint8_t>(get_parameter("handle").as_int());
    options.frame_id = frame_id_;
    options.clock = get_clock();
    sink = std::make_unique<audio2_stream::ChunkSink>(transport_, std::move(writer), options);
    return std::nullopt;
  }


  // Guards the streams and the capture state below: the pre-shutdown callback runs in another
  // thread than the executor's callbacks
  std::mutex streams_mutex_;
  std::vector<std::unique_ptr<AudioStream>> audio_streams_;
  // The capture stream, in audio_streams_, or nullptr if not capturing
  AudioStream * capture_stream_ = nullptr;
  // Whether capture should run: set by auto_start or ~/start_capture, cleared by ~/stop_capture
  bool capture_wanted_ = false;
  // When to try again to start capture
  Clock::time_point retry_at_{};
  // Failed starts in a row, or unexpected stops followed by them
  int failures_ = 0;
  // Why capture last failed to start or stopped, for diagnostics
  std::string last_failure_;
  // Frames dropped by the streams, as last reported to diagnostics
  uint64_t dropped_reported_ = 0;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  audio2_stream::logging::LogFramesCallbackHandle::SharedPtr log_frames_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<audio2_stream::NodeDiagnostics> diagnostics_;
  std::shared_ptr<audio2_stream::EchoReference> echo_reference_;
  rclcpp::PreShutdownCallbackHandle shutdown_callback_;
  std::string frame_id_;
  // How the captured audio is sent (audio_transport)
  std::shared_ptr<audio2_stream::AudioTransport> transport_;
};

#endif  // NODES__AUDIO2_CAPTURE_NODE_HPP_
