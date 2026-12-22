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

// How the websocket transport carries a chunk: one binary WebSocket message, a fixed header of
// HEADER_BYTES then the description, the frame id and the samples. doc/wire_format.md describes
// it for other implementations, such as a browser's.
#ifndef WIRE_FORMAT_HPP_
#define WIRE_FORMAT_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "audio2_stream/ChunkEvent.hpp"
#include "rclcpp/time.hpp"

namespace audio2_websocket
{

// The first bytes of every message
inline constexpr char MAGIC[4] = {'A', '2', 'C', 'H'};
inline constexpr uint8_t VERSION = 1;
inline constexpr std::size_t HEADER_BYTES = 48;

// flags
inline constexpr uint8_t FLAG_END = 0x01;

// How the samples are encoded
enum class SampleEncoding : uint8_t
{
  NONE = 0,  // an end message, which has no samples
  S16LE = 1,  // 16-bit signed integers, little-endian, full scale 32767
  F32LE = 2,  // 32-bit floats, little-endian, full scale 1.0
};

// Limits of the audio a message may carry
inline constexpr uint32_t MAX_SAMPLE_RATE = 768000;
inline constexpr uint16_t MAX_CHANNELS = 64;

// The SampleEncoding of a websocket.encoding parameter's value ("s16le" or "f32le"), or nullopt
std::optional<SampleEncoding> parse_sample_encoding(const std::string & name);

// The message of a chunk, its audio encoded as encoding. Returns an error message for a chunk
// that cannot be sent: one whose audio has no format, or too long a description or frame id.
std::optional<std::string> encode_message(
  const audio2_stream::ChunkEvent & chunk,
  SampleEncoding encoding, std::string & message);

// The chunk of a message. A stamp of 0 (not known) becomes now. Returns why, for a message that
// is not a chunk of this format.
std::optional<std::string> decode_message(
  const std::string & message, const rclcpp::Time & now,
  audio2_stream::ChunkEvent & chunk);

}  // namespace audio2_websocket

#endif  // WIRE_FORMAT_HPP_
