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

// The audio transport "audio_common": audio2 nodes listen to audio_common's raw audio
// (audio_common_msgs/AudioData, or AudioDataStamped) directly, as audio_common_to_audio2 would
// publish it. The endpoint is the audio's topic. It only listens: audio_common audio has one
// format and no streams, so audio2_to_audio_common publishes it.
//
// audio_common audio has no stream id, sequence numbers or end, so the listener makes them:
// each run of audio, until none arrives for idle_timeout seconds, is a stream, its chunks
// numbered as they arrive. A lost message cannot be seen, and audio from several publishers on
// one topic is taken as one stream.

#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/stream_header.hpp"
#include "audio_common_msgs/msg/audio_data.hpp"
#include "audio_common_msgs/msg/audio_data_stamped.hpp"
#include "audio_common_msgs/msg/audio_info.hpp"
#include "bridge_format.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace audio2_audio_common
{

namespace
{

using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
using StreamHeader = audio2_stream_msgs::msg::StreamHeader;
using AudioData = audio_common_msgs::msg::AudioData;
using AudioDataStamped = audio_common_msgs::msg::AudioDataStamped;
using AudioInfo = audio_common_msgs::msg::AudioInfo;
using Clock = std::chrono::steady_clock;

// The transport's parameters, the same for each of a node's listeners
struct Settings
{
  bool stamped = false;
  std::string info_topic;
  RawFormat format;
  std::string description;
  uint8_t handle = StreamHeader::HANDLE_MIX;
  std::string frame_id;
  std::chrono::duration<double> idle_timeout{1.0};
};

// What a listener's subscriptions and timer share. They are called from the node's executor,
// in its default callback group, so never at once; the mutex is for the listener's destructor.
class Listening
{
public:
  Listening(
    rclcpp::Node & node, const Settings & settings, std::string description,
    audio2_stream::ChunkCallback on_chunk)
  : node_(node), settings_(settings), format_(settings.format),
    description_(std::move(description)), on_chunk_(std::move(on_chunk)) {}

  void on_info(const AudioInfo & info)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_) {
      return;
    }
    if (!is_raw_coding(info.coding_format)) {
      set_error("the audio is " + info.coding_format + ", not raw samples: set audio_capture's "
        "format parameter to wave");
      return;
    }
    const auto encoding = parse_sample_format(info.sample_format);
    if (!encoding || info.sample_rate == 0 || info.channels == 0) {
      set_error("cannot take audio of sample_format " + info.sample_format + ", " +
        std::to_string(info.sample_rate) + " Hz, " + std::to_string(info.channels) +
        " channels: the sample format must be one of " + SAMPLE_FORMAT_NAMES);
      return;
    }
    RawFormat format;
    format.sample_rate = static_cast<int>(info.sample_rate);
    format.channels = info.channels;
    format.encoding = *encoding;
    if (error_) {
      RCLCPP_INFO(node_.get_logger(), "AudioInfo now gives a format audio_common takes");
      error_.reset();
    }
    if (!(format == format_)) {
      RCLCPP_INFO(node_.get_logger(), "audio_common format from AudioInfo: %d Hz, %d channels, "
        "%s", format.sample_rate, format.channels, format.sample_format().c_str());
      // A stream has one format
      end_stream();
      format_ = format;
      partial_.clear();
    }
  }

  void on_audio(const std::vector<uint8_t> & data, const std_msgs::msg::Header * header)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_) {
      return;
    }
    if (error_) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 10000,
        "Dropping audio_common audio: %s", error_->c_str());
      return;
    }
    // Whole frames only; a partial frame waits for the rest
    partial_.insert(partial_.end(), data.begin(), data.end());
    const std::size_t frame_bytes = format_.frame_bytes();
    const std::size_t whole = partial_.size() / frame_bytes * frame_bytes;
    if (whole == 0) {
      return;
    }
    if (!uuid_) {
      uuid_ = generate_uuid();
      sequence_ = 0;
    }
    AudioChunk chunk;
    chunk.header.stamp = header ? rclcpp::Time(header->stamp) : node_.now();
    chunk.header.frame_id = header && !header->frame_id.empty() ?
      header->frame_id : settings_.frame_id;
    fill_stream(chunk.stream);
    chunk.stream.sequence = ++sequence_;
    chunk.stream.encoding = format_.encoding;
    chunk.stream.sample_rate = static_cast<uint32_t>(format_.sample_rate);
    chunk.stream.channels = static_cast<uint16_t>(format_.channels);
    chunk.data.assign(partial_.begin(), partial_.begin() + static_cast<std::ptrdiff_t>(whole));
    partial_.erase(partial_.begin(), partial_.begin() + static_cast<std::ptrdiff_t>(whole));
    last_audio_ = Clock::now();
    deliver(chunk);
  }

  void on_timer()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_ && uuid_ && Clock::now() - last_audio_ > settings_.idle_timeout) {
      end_stream();
    }
  }

  // No more calls of the callback, once one in progress has returned
  void stop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_ = false;
  }

private:
  // Hand the node a chunk. Called with mutex_ held.
  void deliver(const AudioChunk & chunk)
  {
    audio2_stream::ChunkEvent event;
    if (auto err = audio2_stream::decode_chunk(chunk, event)) {
      RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
        "Cannot decode audio_common audio: %s", err->c_str());
      return;
    }
    on_chunk_(std::move(event));
  }

  // End the stream, if one is going on. Called with mutex_ held.
  void end_stream()
  {
    if (!uuid_) {
      return;
    }
    AudioChunk chunk;
    chunk.header.stamp = node_.now();
    chunk.header.frame_id = settings_.frame_id;
    fill_stream(chunk.stream);
    chunk.stream.sequence = StreamHeader::SEQUENCE_EOS;
    uuid_.reset();
    partial_.clear();
    deliver(chunk);
  }

  void fill_stream(StreamHeader & stream) const
  {
    stream.uuid = *uuid_;
    stream.description = description_;
    stream.handle = settings_.handle;
    stream.volume = 1.0f;
  }

  // Called with mutex_ held
  void set_error(const std::string & error)
  {
    if (error_ != error) {
      RCLCPP_ERROR(node_.get_logger(), "%s", error.c_str());
    }
    end_stream();
    error_ = error;
  }

  rclcpp::Node & node_;
  const Settings settings_;
  std::mutex mutex_;
  bool active_ = true;
  RawFormat format_;
  std::string description_;
  audio2_stream::ChunkCallback on_chunk_;
  // Why audio is dropped, if it is
  std::optional<std::string> error_;
  // The stream going on, if any
  std::optional<unique_identifier_msgs::msg::UUID> uuid_;
  uint32_t sequence_ = 0;
  Clock::time_point last_audio_{};
  // Bytes of a frame not yet complete
  std::vector<uint8_t> partial_;
};

class AudioCommonListener : public audio2_stream::ChunkListener
{
public:
  explicit AudioCommonListener(std::shared_ptr<Listening> listening)
  : listening_(std::move(listening)) {}

  ~AudioCommonListener() override
  {
    timer_.reset();
    info_subscription_.reset();
    stamped_subscription_.reset();
    audio_subscription_.reset();
    // A callback the executor has already started may still run: wait for it, and stop others
    listening_->stop();
  }

  AudioCommonListener(const AudioCommonListener &) = delete;
  AudioCommonListener & operator=(const AudioCommonListener &) = delete;

  std::shared_ptr<Listening> listening_;
  rclcpp::Subscription<AudioData>::SharedPtr audio_subscription_;
  rclcpp::Subscription<AudioDataStamped>::SharedPtr stamped_subscription_;
  rclcpp::Subscription<AudioInfo>::SharedPtr info_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

class AudioCommonTransport : public audio2_stream::AudioTransport
{
public:
  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override
  {
    try {
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.read_only = true;
      auto declare = [&node, &name, &desc](const std::string & parameter, auto value,
        const std::string & description, const std::string & constraints = "") {
          desc.description = description;
          desc.additional_constraints = constraints;
          return node.declare_parameter(name + "." + parameter, value, desc);
        };
      Settings settings;
      settings.stamped = declare("stamped", false,
          "Take audio_common_msgs/AudioDataStamped, with its header's stamp and frame_id, "
          "rather than AudioData");
      settings.info_topic = declare("info_topic", std::string("audio_info"),
          "Topic of AudioInfo, which gives the audio's format",
          "Empty to take the format from sample_rate, channels and sample_format only.");
      settings.format.sample_rate = static_cast<int>(declare("sample_rate", int64_t{16000},
          "Sample rate of the audio, until AudioInfo gives it"));
      settings.format.channels = static_cast<int>(declare("channels", int64_t{1},
          "Channels of the audio, until AudioInfo gives them"));
      const std::string sample_format = declare("sample_format", std::string("S16LE"),
          "Sample format of the audio, until AudioInfo gives it",
          std::string("One of ") + SAMPLE_FORMAT_NAMES + ".");
      settings.description = declare("description", std::string(""),
          "StreamHeader.description of the streams received",
          "Empty for \"audio_common\" and the audio's topic.");
      const int64_t handle = declare("handle", int64_t{StreamHeader::HANDLE_MIX},
          "StreamHeader.handle of the streams received: how a play node mixes them with others");
      settings.frame_id = declare("frame_id", std::string(""),
          "header.frame_id of the chunks received",
          "With stamped, the frame_id of the audio's own header, unless that is empty.");
      const double idle_timeout = declare("idle_timeout", 1.0,
          "A stream ends after this many seconds without audio",
          "Audio after that starts a new stream.");

      const auto encoding = parse_sample_format(sample_format);
      if (!encoding || settings.format.sample_rate <= 0 || settings.format.channels <= 0) {
        return "invalid audio format: " + name + ".sample_rate and " + name + ".channels must "
               "be positive, and " + name + ".sample_format one of " + SAMPLE_FORMAT_NAMES;
      }
      settings.format.encoding = *encoding;
      if (handle < 0 || handle > 255) {
        return name + ".handle must be from 0 to 255";
      }
      settings.handle = static_cast<uint8_t>(handle);
      if (!(idle_timeout > 0.0)) {
        return name + ".idle_timeout must be positive";
      }
      settings.idle_timeout = std::chrono::duration<double>(idle_timeout);
      settings_ = settings;
    } catch (const std::exception & e) {
      return std::string(e.what());
    }
    node_ = &node;
    return std::nullopt;
  }

  std::optional<std::string> open_writer(
    const std::string &,
    std::unique_ptr<audio2_stream::ChunkWriter> &) override
  {
    return std::string("the audio_common transport only receives: to send audio2 audio to "
             "audio_common, publish it with the ros transport and bridge it with "
             "audio2_to_audio_common");
  }

  std::optional<std::string> listen(
    const std::string & endpoint, audio2_stream::ChunkCallback on_chunk,
    std::unique_ptr<audio2_stream::ChunkListener> & listener) override
  {
    if (!node_) {
      return std::string("the transport is not initialized");
    }
    if (!on_chunk) {
      return std::string("no callback");
    }
    try {
      const std::string description = settings_.description.empty() ?
        "audio_common " + endpoint : settings_.description;
      auto listening = std::make_shared<Listening>(*node_, settings_, description,
          std::move(on_chunk));
      auto made = std::make_unique<AudioCommonListener>(listening);
      if (settings_.stamped) {
        made->stamped_subscription_ = node_->create_subscription<AudioDataStamped>(endpoint, 100,
            [listening](const AudioDataStamped & msg) {
              listening->on_audio(msg.audio.data, &msg.header);
            });
      } else {
        made->audio_subscription_ = node_->create_subscription<AudioData>(endpoint, 100,
            [listening](const AudioData & msg) {listening->on_audio(msg.data, nullptr);});
      }
      if (!settings_.info_topic.empty()) {
        made->info_subscription_ = node_->create_subscription<AudioInfo>(settings_.info_topic, 10,
            [listening](const AudioInfo & msg) {listening->on_info(msg);});
      }
      made->timer_ = node_->create_wall_timer(std::chrono::milliseconds(100),
          [listening]() {listening->on_timer();});
      listener = std::move(made);
    } catch (const std::exception & e) {
      return "cannot subscribe to topic " + endpoint + ": " + e.what();
    }
    return std::nullopt;
  }

  bool calls_from_executor() const override {return true;}

private:
  rclcpp::Node * node_ = nullptr;
  Settings settings_;
};

}  // namespace audio2_audio_common

PLUGINLIB_EXPORT_CLASS(audio2_audio_common::AudioCommonTransport, audio2_stream::AudioTransport)
