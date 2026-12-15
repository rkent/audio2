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

// What the two bridges share: the raw formats audio_common's AudioData carries, by the names
// audio_common (GStreamer) gives them, and the audio2 chunk encodings they match.
#ifndef BRIDGE_FORMAT_HPP_
#define BRIDGE_FORMAT_HPP_

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <random>
#include <string>

#include "audio2_stream_msgs/msg/stream_header.hpp"
#include "unique_identifier_msgs/msg/uuid.hpp"

namespace audio2_audio_common
{

// The sample formats the bridges take: those audio2 chunks carry raw
inline constexpr const char * SAMPLE_FORMAT_NAMES = "S16LE, F32LE";

// Raw audio of fixed format, as audio_common's AudioInfo describes it
struct RawFormat
{
  int sample_rate = 16000;
  int channels = 1;
  // StreamHeader::ENCODING_PCM_S16LE or ENCODING_PCM_F32LE
  uint8_t encoding = audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_S16LE;

  std::size_t sample_bytes() const
  {
    return encoding == audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_F32LE ? 4 : 2;
  }
  std::size_t frame_bytes() const {return sample_bytes() * static_cast<std::size_t>(channels);}
  // AudioInfo.sample_format
  std::string sample_format() const
  {
    return encoding == audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_F32LE ?
           "F32LE" : "S16LE";
  }
  bool operator==(const RawFormat & other) const
  {
    return sample_rate == other.sample_rate && channels == other.channels &&
           encoding == other.encoding;
  }
};

inline std::string upper(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
      return static_cast<char>(std::toupper(c));
    });
  return text;
}

// The StreamHeader encoding of an AudioInfo.sample_format, such as "S16LE", or nullopt for one
// the bridges do not take
inline std::optional<uint8_t> parse_sample_format(const std::string & name)
{
  const std::string format = upper(name);
  if (format == "S16LE") {
    return audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_S16LE;
  }
  if (format == "F32LE") {
    return audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_F32LE;
  }
  return std::nullopt;
}

// Whether an AudioInfo.coding_format is raw samples, as audio_capture sends with format wave
// (an empty one is taken as raw too)
inline bool is_raw_coding(const std::string & coding_format)
{
  const std::string coding = upper(coding_format);
  return coding.empty() || coding == "WAVE" || coding == "RAW" || coding == "PCM";
}

// Random (version 4) UUID, for a new stream
inline unique_identifier_msgs::msg::UUID generate_uuid()
{
  unique_identifier_msgs::msg::UUID uuid;
  std::random_device rd;
  for (std::size_t i = 0; i < uuid.uuid.size(); i += sizeof(uint32_t)) {
    const uint32_t r = rd();
    std::memcpy(&uuid.uuid[i], &r, sizeof(r));
  }
  uuid.uuid[6] = (uuid.uuid[6] & 0x0F) | 0x40;  // version 4
  uuid.uuid[8] = (uuid.uuid[8] & 0x3F) | 0x80;  // RFC 9562 variant
  return uuid;
}

}  // namespace audio2_audio_common

#endif  // BRIDGE_FORMAT_HPP_
