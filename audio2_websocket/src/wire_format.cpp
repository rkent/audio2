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

#include "wire_format.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <limits>
#include <string>
#include <type_traits>

#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/stream_header.hpp"

namespace audio2_websocket
{

namespace
{

using audio2_stream_msgs::msg::StreamHeader;

// Byte offsets of the header's fields
constexpr std::size_t VERSION_AT = 4;
constexpr std::size_t FLAGS_AT = 5;
constexpr std::size_t HANDLE_AT = 6;
constexpr std::size_t ENCODING_AT = 7;
constexpr std::size_t STREAM_ID_AT = 8;
constexpr std::size_t SEQUENCE_AT = 24;
constexpr std::size_t SAMPLE_RATE_AT = 28;
constexpr std::size_t CHANNELS_AT = 32;
constexpr std::size_t DESCRIPTION_LENGTH_AT = 34;
constexpr std::size_t FRAME_ID_LENGTH_AT = 36;
constexpr std::size_t STAMP_AT = 40;

template<typename T>
void put(std::string & message, std::size_t at, T value)
{
  using U = std::make_unsigned_t<T>;
  auto bits = static_cast<U>(value);
  for (std::size_t i = 0; i < sizeof(T); ++i) {
    message[at + i] = static_cast<char>(bits & 0xFF);
    bits = static_cast<U>(bits >> 8);
  }
}

template<typename T>
T get(const std::string & message, std::size_t at)
{
  using U = std::make_unsigned_t<T>;
  U bits = 0;
  for (std::size_t i = sizeof(T); i-- > 0; ) {
    bits = static_cast<U>((bits << 8) | static_cast<uint8_t>(message[at + i]));
  }
  return static_cast<T>(bits);
}

std::size_t sample_bytes(SampleEncoding encoding)
{
  return encoding == SampleEncoding::F32LE ? 4 : 2;
}

uint8_t header_encoding(SampleEncoding encoding)
{
  return encoding == SampleEncoding::F32LE ?
         StreamHeader::ENCODING_PCM_F32LE : StreamHeader::ENCODING_PCM_S16LE;
}

}  // namespace

std::optional<SampleEncoding> parse_sample_encoding(const std::string & name)
{
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  if (lower == "s16le") {
    return SampleEncoding::S16LE;
  }
  if (lower == "f32le") {
    return SampleEncoding::F32LE;
  }
  return std::nullopt;
}

std::optional<std::string> encode_message(
  const audio2_stream::ChunkEvent & chunk,
  SampleEncoding encoding, std::string & message)
{
  constexpr std::size_t max_text = std::numeric_limits<uint16_t>::max();
  if (chunk.description.size() > max_text || chunk.frame_id.size() > max_text) {
    return std::string("the description or frame id is longer than 65535 bytes");
  }
  // The samples, encoded as an AudioChunk's are
  audio2_stream_msgs::msg::AudioChunk encoded;
  if (!chunk.end) {
    const auto & audio = chunk.audio;
    if (audio.samplerate <= 0 || static_cast<uint32_t>(audio.samplerate) > MAX_SAMPLE_RATE ||
      audio.channels <= 0 || audio.channels > MAX_CHANNELS)
    {
      return "cannot send audio of " + std::to_string(audio.samplerate) + " Hz, " +
             std::to_string(audio.channels) + " channels";
    }
    if (encoding == SampleEncoding::NONE) {
      return std::string("no sample encoding");
    }
    audio2_stream::ChunkEncoding chunk_encoding;
    chunk_encoding.encoding = header_encoding(encoding);
    if (auto err = audio2_stream::encode_chunk_audio(audio.samples.data(), audio.frames(),
        audio.channels, audio.samplerate, chunk_encoding, encoded))
    {
      return err;
    }
  }

  message.assign(HEADER_BYTES, '\0');
  std::memcpy(message.data(), MAGIC, sizeof(MAGIC));
  put<uint8_t>(message, VERSION_AT, VERSION);
  put<uint8_t>(message, FLAGS_AT, chunk.end ? FLAG_END : 0);
  put<uint8_t>(message, HANDLE_AT, chunk.handle);
  put<uint8_t>(message, ENCODING_AT,
    static_cast<uint8_t>(chunk.end ? SampleEncoding::NONE : encoding));
  std::memcpy(message.data() + STREAM_ID_AT, chunk.stream_id.data(), chunk.stream_id.size());
  put<uint32_t>(message, SEQUENCE_AT, chunk.end ? 0 : chunk.sequence);
  put<uint32_t>(message, SAMPLE_RATE_AT,
    chunk.end ? 0 : static_cast<uint32_t>(chunk.audio.samplerate));
  put<uint16_t>(message, CHANNELS_AT,
    chunk.end ? 0 : static_cast<uint16_t>(chunk.audio.channels));
  put<uint16_t>(message, DESCRIPTION_LENGTH_AT, static_cast<uint16_t>(chunk.description.size()));
  put<uint16_t>(message, FRAME_ID_LENGTH_AT, static_cast<uint16_t>(chunk.frame_id.size()));
  put<int64_t>(message, STAMP_AT, chunk.stamp.nanoseconds());
  message += chunk.description;
  message += chunk.frame_id;
  message.append(reinterpret_cast<const char *>(encoded.data.data()), encoded.data.size());
  return std::nullopt;
}

std::optional<std::string> decode_message(
  const std::string & message, const rclcpp::Time & now,
  audio2_stream::ChunkEvent & chunk)
{
  if (message.size() < HEADER_BYTES || std::memcmp(message.data(), MAGIC, sizeof(MAGIC)) != 0) {
    return std::string("not an audio2 chunk message");
  }
  const auto version = get<uint8_t>(message, VERSION_AT);
  if (version != VERSION) {
    return "message version " + std::to_string(version) + ", not " + std::to_string(VERSION);
  }
  const auto flags = get<uint8_t>(message, FLAGS_AT);
  const auto encoding = static_cast<SampleEncoding>(get<uint8_t>(message, ENCODING_AT));
  const auto sample_rate = get<uint32_t>(message, SAMPLE_RATE_AT);
  const auto channels = get<uint16_t>(message, CHANNELS_AT);
  const std::size_t description_length = get<uint16_t>(message, DESCRIPTION_LENGTH_AT);
  const std::size_t frame_id_length = get<uint16_t>(message, FRAME_ID_LENGTH_AT);
  const std::size_t samples_at = HEADER_BYTES + description_length + frame_id_length;
  if (samples_at > message.size()) {
    return std::string("the message is shorter than its header says");
  }

  chunk = audio2_stream::ChunkEvent();
  chunk.end = (flags & FLAG_END) != 0;
  chunk.handle = get<uint8_t>(message, HANDLE_AT);
  std::memcpy(chunk.stream_id.data(), message.data() + STREAM_ID_AT, chunk.stream_id.size());
  chunk.sequence = chunk.end ? 0 : get<uint32_t>(message, SEQUENCE_AT);
  chunk.description = message.substr(HEADER_BYTES, description_length);
  chunk.frame_id = message.substr(HEADER_BYTES + description_length, frame_id_length);
  const auto stamp = get<int64_t>(message, STAMP_AT);
  chunk.stamp = stamp == 0 ? now : rclcpp::Time(stamp, now.get_clock_type());
  if (chunk.end) {
    return std::nullopt;
  }

  if (encoding != SampleEncoding::S16LE && encoding != SampleEncoding::F32LE) {
    return "unknown sample encoding " + std::to_string(static_cast<int>(encoding));
  }
  if (sample_rate == 0 || sample_rate > MAX_SAMPLE_RATE || channels == 0 ||
    channels > MAX_CHANNELS)
  {
    return "cannot take audio of " + std::to_string(sample_rate) + " Hz, " +
           std::to_string(channels) + " channels";
  }
  const std::size_t sample_count = message.size() - samples_at;
  if (sample_count % (sample_bytes(encoding) * channels) != 0) {
    return std::string("the samples are not whole frames");
  }
  audio2_stream_msgs::msg::AudioChunk encoded;
  encoded.stream.encoding = header_encoding(encoding);
  encoded.stream.sample_rate = sample_rate;
  encoded.stream.channels = channels;
  encoded.data.assign(message.begin() + static_cast<std::ptrdiff_t>(samples_at), message.end());
  return audio2_stream::decode_chunk_audio(encoded, chunk.audio);
}

}  // namespace audio2_websocket
