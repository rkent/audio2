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

// audio2_to_audio_common: publishes an audio2 AudioChunk stream as audio_common's raw audio,
// in the one format audio_common's consumers (such as audio_play with format wave) are set
// for: AudioData on audio, AudioDataStamped on audio_stamped, and AudioInfo on audio_info.
#ifndef AUDIO2_TO_AUDIO_COMMON_HPP_
#define AUDIO2_TO_AUDIO_COMMON_HPP_

#include <chrono>
#include <cstdint>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "audio2_stream/AudioConverter.hpp"
#include "audio2_stream/chunk_codec.hpp"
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

class Audio2ToAudioCommon : public rclcpp::Node
{
public:
  using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
  using StreamHeader = audio2_stream_msgs::msg::StreamHeader;
  using AudioData = audio_common_msgs::msg::AudioData;
  using AudioDataStamped = audio_common_msgs::msg::AudioDataStamped;
  using AudioInfo = audio_common_msgs::msg::AudioInfo;
  using Clock = std::chrono::steady_clock;

  explicit Audio2ToAudioCommon(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("audio2_to_audio_common", options)
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.read_only = true;
    auto declare = [this, &desc](const std::string & name, auto value,
      const std::string & description, const std::string & constraints = "") {
        desc.description = description;
        desc.additional_constraints = constraints;
        return this->declare_parameter(name, value, desc);
      };
    const std::string chunk_topic = declare("chunk_topic", std::string("captured_audio_chunks"),
        "Topic of the AudioChunk streams to publish as audio_common audio");
    const std::string audio_topic = declare("audio_topic", std::string("audio"),
        "Topic of the AudioData published", "Empty for none.");
    const std::string stamped_topic = declare("stamped_topic", std::string("audio_stamped"),
        "Topic of the AudioDataStamped published, with the chunks' header", "Empty for none.");
    const std::string info_topic = declare("info_topic", std::string("audio_info"),
        "Topic of the AudioInfo published, giving the format", "Empty for none.");
    format_.sample_rate = static_cast<int>(declare("sample_rate", int64_t{16000},
        "Sample rate of the audio published", "Audio of other rates is resampled."));
    format_.channels = static_cast<int>(declare("channels", int64_t{1},
        "Channels of the audio published",
        "More channels are mixed to mono; mono goes to every channel."));
    const std::string sample_format = declare("sample_format", std::string("S16LE"),
        "Sample format of the audio published", std::string("One of ") + SAMPLE_FORMAT_NAMES + ".");
    idle_timeout_ = std::chrono::duration<double>(declare("idle_timeout", 1.0,
        "A stream that sends nothing for this many seconds has ended",
        "Another stream can then be published."));

    const auto encoding = parse_sample_format(sample_format);
    if (!encoding || format_.sample_rate <= 0 || format_.channels <= 0) {
      throw std::invalid_argument("invalid audio format: sample_rate and channels must be "
              "positive, and sample_format one of " + std::string(SAMPLE_FORMAT_NAMES));
    }
    format_.encoding = *encoding;

    if (!audio_topic.empty()) {
      audio_publisher_ = create_publisher<AudioData>(audio_topic, 100);
    }
    if (!stamped_topic.empty()) {
      stamped_publisher_ = create_publisher<AudioDataStamped>(stamped_topic, 100);
    }
    if (!info_topic.empty()) {
      // Kept for subscribers that come later
      info_publisher_ = create_publisher<AudioInfo>(info_topic,
          rclcpp::QoS(1).transient_local());
      AudioInfo info;
      info.channels = static_cast<uint8_t>(format_.channels);
      info.sample_rate = static_cast<uint32_t>(format_.sample_rate);
      info.sample_format = format_.sample_format();
      info.bitrate = static_cast<uint32_t>(format_.sample_rate) *
        static_cast<uint32_t>(format_.frame_bytes()) * 8u;
      info.coding_format = "wave";
      info_publisher_->publish(info);
    }
    chunk_subscription_ = create_subscription<AudioChunk>(chunk_topic,
        audio2_stream::declare_chunk_qos_parameters(*this),
        [this](const AudioChunk & chunk) {on_chunk(chunk);});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
          if (current_ && Clock::now() - last_chunk_ > idle_timeout_) {
            RCLCPP_INFO(get_logger(), "Stream <%s> sent nothing for %.1f s: taking it as ended",
              description_.c_str(), idle_timeout_.count());
            end_stream();
          }
        });
    RCLCPP_INFO(get_logger(), "Publishing audio2 streams from %s as audio_common audio on %s: "
      "%d Hz, %d channels, %s", chunk_topic.c_str(), audio_topic.c_str(), format_.sample_rate,
      format_.channels, format_.sample_format().c_str());
  }

private:
  void on_chunk(const AudioChunk & chunk)
  {
    const bool eos = chunk.stream.sequence == StreamHeader::SEQUENCE_EOS;
    if (!current_) {
      if (eos) {
        return;
      }
      // audio_common audio is one stream: follow this one until it ends
      current_ = chunk.stream.uuid;
      description_ = chunk.stream.description;
      converter_.emplace(format_.sample_rate, format_.channels);
      RCLCPP_INFO(get_logger(), "Publishing stream <%s>", description_.c_str());
    } else if (chunk.stream.uuid.uuid != current_->uuid) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring stream <%s> while "
        "publishing <%s>: audio_common audio is one stream at a time",
        chunk.stream.description.c_str(), description_.c_str());
      return;
    }
    header_ = chunk.header;
    last_chunk_ = Clock::now();
    if (eos) {
      end_stream();
      return;
    }
    audio2_stream::DecodedAudio audio;
    if (auto error = audio2_stream::decode_chunk_audio(chunk, audio)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cannot decode chunk %u of <%s>: %s",
        chunk.stream.sequence, description_.c_str(), error->c_str());
      return;
    }
    try {
      converter_->convert(audio.samples.data(), audio.frames(), audio.samplerate, audio.channels,
        converted_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Cannot convert <%s>: %s", description_.c_str(), e.what());
      return;
    }
    publish(converted_);
  }

  // Publish what the converter holds, and forget the stream
  void end_stream()
  {
    if (converter_) {
      converter_->flush(converted_);
      publish(converted_);
    }
    RCLCPP_INFO(get_logger(), "Finished stream <%s>", description_.c_str());
    current_.reset();
    converter_.reset();
  }

  void publish(const std::vector<float> & samples)
  {
    const std::size_t frames = samples.size() / static_cast<std::size_t>(format_.channels);
    if (frames == 0) {
      return;
    }
    // Encoded as raw chunk audio, whose bytes are what AudioData carries
    audio2_stream::ChunkEncoding encoding;
    encoding.encoding = format_.encoding;
    if (auto error = audio2_stream::encode_chunk_audio(samples.data(), frames, format_.channels,
        format_.sample_rate, encoding, encoded_))
    {
      RCLCPP_ERROR(get_logger(), "Cannot encode audio of <%s>: %s", description_.c_str(),
        error->c_str());
      return;
    }
    if (stamped_publisher_) {
      AudioDataStamped stamped;
      stamped.header = header_;
      stamped.audio.data = encoded_.data;
      stamped_publisher_->publish(stamped);
    }
    if (audio_publisher_) {
      AudioData data;
      data.data = std::move(encoded_.data);
      audio_publisher_->publish(data);
    }
  }

  RawFormat format_;
  std::chrono::duration<double> idle_timeout_{1.0};
  // The stream being published, if any
  std::optional<unique_identifier_msgs::msg::UUID> current_;
  std::string description_;
  std_msgs::msg::Header header_;
  Clock::time_point last_chunk_{};
  std::optional<audio2_stream::AudioConverter> converter_;
  std::vector<float> converted_;
  AudioChunk encoded_;
  rclcpp::Publisher<AudioData>::SharedPtr audio_publisher_;
  rclcpp::Publisher<AudioDataStamped>::SharedPtr stamped_publisher_;
  rclcpp::Publisher<AudioInfo>::SharedPtr info_publisher_;
  rclcpp::Subscription<AudioChunk>::SharedPtr chunk_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace audio2_audio_common

#endif  // AUDIO2_TO_AUDIO_COMMON_HPP_
