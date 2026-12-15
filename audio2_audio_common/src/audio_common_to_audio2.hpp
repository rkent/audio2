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

// audio_common_to_audio2: publishes audio_common's raw audio (audio_common_msgs/AudioData, as
// audio_capture sends it with format wave) as audio2 AudioChunk streams, for audio2's play,
// record and speech-to-text nodes.
#ifndef AUDIO_COMMON_TO_AUDIO2_HPP_
#define AUDIO_COMMON_TO_AUDIO2_HPP_

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/stream_header.hpp"
#include "audio_common_msgs/msg/audio_data.hpp"
#include "audio_common_msgs/msg/audio_data_stamped.hpp"
#include "audio_common_msgs/msg/audio_info.hpp"
#include "bridge_format.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace audio2_audio_common
{

class AudioCommonToAudio2 : public rclcpp::Node
{
public:
  using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
  using StreamHeader = audio2_stream_msgs::msg::StreamHeader;
  using AudioData = audio_common_msgs::msg::AudioData;
  using AudioDataStamped = audio_common_msgs::msg::AudioDataStamped;
  using AudioInfo = audio_common_msgs::msg::AudioInfo;
  using Clock = std::chrono::steady_clock;

  explicit AudioCommonToAudio2(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("audio_common_to_audio2", options)
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.read_only = true;
    auto declare = [this, &desc](const std::string & name, auto value,
      const std::string & description, const std::string & constraints = "") {
        desc.description = description;
        desc.additional_constraints = constraints;
        return this->declare_parameter(name, value, desc);
      };
    const std::string audio_topic = declare("audio_topic", std::string("audio"),
        "Topic of audio_common audio to publish as audio2 chunks",
        "AudioData, or AudioDataStamped if stamped is true.");
    const bool stamped = declare("stamped", false,
        "Take audio_common_msgs/AudioDataStamped, with its header's stamp and frame_id, from "
        "audio_topic (such as audio_stamped), rather than AudioData");
    const std::string info_topic = declare("info_topic", std::string("audio_info"),
        "Topic of AudioInfo, which gives the audio's format",
        "Empty to take the format from sample_rate, channels and sample_format only.");
    format_.sample_rate = static_cast<int>(declare("sample_rate", int64_t{16000},
        "Sample rate of the audio, until AudioInfo gives it"));
    format_.channels = static_cast<int>(declare("channels", int64_t{1},
        "Channels of the audio, until AudioInfo gives them"));
    const std::string sample_format = declare("sample_format", std::string("S16LE"),
        "Sample format of the audio, until AudioInfo gives it",
        std::string("One of ") + SAMPLE_FORMAT_NAMES + ".");
    const std::string chunk_topic = declare("chunk_topic", std::string("captured_audio_chunks"),
        "Topic of the AudioChunk messages published");
    description_ = declare("description", std::string(""),
        "StreamHeader.description of the streams published",
        "Empty for \"audio_common\" and audio_topic.");
    handle_ = static_cast<uint8_t>(declare("handle", int64_t{StreamHeader::HANDLE_MIX},
        "StreamHeader.handle of the streams published: how a play node mixes them with others"));
    frame_id_ = declare("frame_id", std::string(""),
        "header.frame_id of the chunks published",
        "With stamped, the frame_id of the audio's own header, unless that is empty.");
    idle_timeout_ = std::chrono::duration<double>(declare("idle_timeout", 1.0,
        "A stream ends after this many seconds without audio, in seconds",
        "Audio after that starts a new stream."));

    const auto encoding = parse_sample_format(sample_format);
    if (!encoding || format_.sample_rate <= 0 || format_.channels <= 0) {
      throw std::invalid_argument("invalid audio format: sample_rate and channels must be "
              "positive, and sample_format one of " + std::string(SAMPLE_FORMAT_NAMES));
    }
    format_.encoding = *encoding;
    if (description_.empty()) {
      description_ = "audio_common " + audio_topic;
    }

    chunk_publisher_ = create_publisher<AudioChunk>(chunk_topic,
        audio2_stream::declare_chunk_qos_parameters(*this));
    if (stamped) {
      stamped_subscription_ = create_subscription<AudioDataStamped>(audio_topic, 100,
          [this](const AudioDataStamped & msg) {on_audio(msg.audio.data, &msg.header);});
    } else {
      audio_subscription_ = create_subscription<AudioData>(audio_topic, 100,
          [this](const AudioData & msg) {on_audio(msg.data, nullptr);});
    }
    if (!info_topic.empty()) {
      info_subscription_ = create_subscription<AudioInfo>(info_topic, 10,
          [this](const AudioInfo & msg) {on_info(msg);});
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
          std::lock_guard<std::mutex> lock(mutex_);
          if (uuid_ && Clock::now() - last_audio_ > idle_timeout_) {
            end_stream();
          }
        });
    // End the stream at shutdown, while its end can still be published
    shutdown_callback_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        end_stream();
      });
    RCLCPP_INFO(get_logger(), "Publishing audio_common audio from %s on %s as audio2 chunks",
      audio_topic.c_str(), chunk_topic.c_str());
  }

  ~AudioCommonToAudio2() override
  {
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_callback_);
  }

  AudioCommonToAudio2(const AudioCommonToAudio2 &) = delete;
  AudioCommonToAudio2 & operator=(const AudioCommonToAudio2 &) = delete;

private:
  void on_info(const AudioInfo & info)
  {
    std::lock_guard<std::mutex> lock(mutex_);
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
      RCLCPP_INFO(get_logger(), "AudioInfo now gives a format the bridge takes");
      error_.reset();
    }
    if (!(format == format_)) {
      RCLCPP_INFO(get_logger(), "Audio format from AudioInfo: %d Hz, %d channels, %s",
        format.sample_rate, format.channels, format.sample_format().c_str());
      // A stream has one format
      end_stream();
      format_ = format;
      partial_.clear();
    }
  }

  void on_audio(const std::vector<uint8_t> & data, const std_msgs::msg::Header * header)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (error_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Dropping audio: %s",
        error_->c_str());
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
    if (header) {
      chunk.header.stamp = header->stamp;
    } else {
      chunk.header.stamp = now();
    }
    chunk.header.frame_id = header && !header->frame_id.empty() ? header->frame_id : frame_id_;
    fill_stream(chunk.stream);
    chunk.stream.sequence = ++sequence_;
    chunk.stream.encoding = format_.encoding;
    chunk.stream.sample_rate = static_cast<uint32_t>(format_.sample_rate);
    chunk.stream.channels = static_cast<uint16_t>(format_.channels);
    chunk.data.assign(partial_.begin(), partial_.begin() + static_cast<std::ptrdiff_t>(whole));
    partial_.erase(partial_.begin(), partial_.begin() + static_cast<std::ptrdiff_t>(whole));
    chunk_publisher_->publish(chunk);
    last_audio_ = Clock::now();
  }

  // Publish the end of the stream, if one is going on. Called with mutex_ held.
  void end_stream()
  {
    if (!uuid_) {
      return;
    }
    AudioChunk chunk;
    chunk.header.stamp = now();
    chunk.header.frame_id = frame_id_;
    fill_stream(chunk.stream);
    chunk.stream.sequence = StreamHeader::SEQUENCE_EOS;
    chunk_publisher_->publish(chunk);
    uuid_.reset();
    partial_.clear();
  }

  void fill_stream(StreamHeader & stream) const
  {
    stream.uuid = *uuid_;
    stream.description = description_;
    stream.handle = handle_;
    stream.volume = 1.0f;
  }

  // Called with mutex_ held
  void set_error(const std::string & error)
  {
    if (error_ != error) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    }
    end_stream();
    error_ = error;
  }

  std::mutex mutex_;
  RawFormat format_;
  std::string description_;
  std::string frame_id_;
  std::chrono::duration<double> idle_timeout_{1.0};
  // Why audio is dropped, if it is
  std::optional<std::string> error_;
  // The stream going on, if any
  std::optional<unique_identifier_msgs::msg::UUID> uuid_;
  uint32_t sequence_ = 0;
  Clock::time_point last_audio_{};
  // Bytes of a frame not yet complete
  std::vector<uint8_t> partial_;
  uint8_t handle_ = StreamHeader::HANDLE_MIX;
  rclcpp::Publisher<AudioChunk>::SharedPtr chunk_publisher_;
  rclcpp::Subscription<AudioData>::SharedPtr audio_subscription_;
  rclcpp::Subscription<AudioDataStamped>::SharedPtr stamped_subscription_;
  rclcpp::Subscription<AudioInfo>::SharedPtr info_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::PreShutdownCallbackHandle shutdown_callback_;
};

}  // namespace audio2_audio_common

#endif  // AUDIO_COMMON_TO_AUDIO2_HPP_
