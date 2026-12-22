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


#ifndef AUDIO2_STREAM__CHUNK_CODEC_HPP_
#define AUDIO2_STREAM__CHUNK_CODEC_HPP_

// The audio of AudioChunk messages: encoding it as StreamHeader.encoding says, and decoding it.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/ChunkEvent.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/node.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "audio2_stream_msgs/msg/stream_header.hpp"

namespace audio2_stream
{

// How to encode the audio of AudioChunk messages
struct ChunkEncoding
{
  // StreamHeader::ENCODING_*
  uint8_t encoding = audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_S16LE;
  // For ENCODING_SNDFILE, the libsndfile format to write, such as SF_FORMAT_FLAC | SF_FORMAT_PCM_16
  int sf_format = 0;
};

// The names of the encodings a node's chunk_encoding parameter takes, for its description
inline constexpr const char * CHUNK_ENCODING_NAMES =
  "s16le (raw 16-bit PCM), f32le (raw 32-bit float PCM), wav (WAV files with float samples) or "
  "flac (FLAC files, 16-bit)";

// The encoding for a chunk_encoding parameter's value (one of CHUNK_ENCODING_NAMES), or
// nullopt for an unknown name
AUDIO2_STREAM_PUBLIC
std::optional<ChunkEncoding> parse_chunk_encoding(const std::string & name);

// Declare a node's read-only chunk_encoding parameter, for the chunks it publishes, and return
// its encoding. Throws std::invalid_argument for an unknown name, which stops the node.
AUDIO2_STREAM_PUBLIC
ChunkEncoding declare_chunk_encoding_parameter(rclcpp::Node & node);

// Decode the audio of an AudioChunk, in the format its header gives
AUDIO2_STREAM_PUBLIC
std::optional<std::string> decode_chunk_audio(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  DecodedAudio & out);

// The ChunkEvent of an AudioChunk: its stream, sequence and header, and its audio decoded (an
// end-of-stream chunk is not decoded). Returns why, for a chunk whose audio cannot be decoded
// or has no format; out then has all but the audio, so the caller can name the chunk.
AUDIO2_STREAM_PUBLIC
std::optional<std::string> decode_chunk(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  ChunkEvent & out);

// The sample rate and channel count of an AudioChunk's audio, without decoding it
AUDIO2_STREAM_PUBLIC
std::optional<std::string> chunk_audio_format(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  int & samplerate, int & channels);

// Encode frames frames of interleaved float audio as the audio of an AudioChunk: set its data,
// and the encoding, sample_rate and channels of its header
AUDIO2_STREAM_PUBLIC
std::optional<std::string> encode_chunk_audio(
  const float * samples, std::size_t frames, int channels, int samplerate,
  const ChunkEncoding & encoding, audio2_stream_msgs::msg::AudioChunk & chunk);

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__CHUNK_CODEC_HPP_
