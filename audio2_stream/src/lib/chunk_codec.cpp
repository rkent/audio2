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


#include "audio2_stream/chunk_codec.hpp"

#include <algorithm>
#include <bit>  // NOLINT(build/include_order): C++20, which cpplint does not know
#include <cstring>
#include <limits>
#include <stdexcept>

#include <sndfile.hh>
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/config.hpp"

namespace audio2_stream
{

namespace
{

using StreamHeader = audio2_stream_msgs::msg::StreamHeader;

// Frames decoded from a sound file chunk at a time
constexpr int DECODE_FRAMES = 1024;

// Reverse the bytes of each Sample-sized value in data, for a big-endian computer: raw chunks
// are little-endian
template<typename Sample>
void swap_to_little_endian(uint8_t * data, std::size_t count)
{
  if constexpr (std::endian::native == std::endian::big) {
    for (std::size_t i = 0; i < count; ++i) {
      std::reverse(data + i * sizeof(Sample), data + (i + 1) * sizeof(Sample));
    }
  } else {
    (void)data;
    (void)count;
  }
}

// The size in bytes of a sample of a raw encoding, or 0 for one that is not raw
std::size_t raw_sample_bytes(uint8_t encoding)
{
  switch (encoding) {
    case StreamHeader::ENCODING_PCM_S16LE:
      return sizeof(int16_t);
    case StreamHeader::ENCODING_PCM_F32LE:
      return sizeof(float);
    default:
      return 0;
  }
}

// Check that a raw chunk's header gives its format, and that its data is whole frames
std::optional<std::string> check_raw(
  const audio2_stream_msgs::msg::AudioChunk & chunk, std::size_t sample_bytes)
{
  const auto & header = chunk.stream;
  if (header.sample_rate == 0 || header.channels == 0) {
    return "the chunk's header gives no sample rate or channel count";
  }
  if (header.sample_rate > static_cast<uint32_t>(std::numeric_limits<int>::max())) {
    return "the chunk's sample rate is out of range";
  }
  const std::size_t frame_bytes = sample_bytes * header.channels;
  if (chunk.data.size() % frame_bytes != 0) {
    return "the chunk's " + std::to_string(chunk.data.size()) + " bytes are not whole frames of " +
           std::to_string(header.channels) + " channels";
  }
  return std::nullopt;
}

std::optional<std::string> decode_raw(
  const audio2_stream_msgs::msg::AudioChunk & chunk, std::size_t sample_bytes,
  DecodedAudio & out)
{
  if (auto err = check_raw(chunk, sample_bytes)) {
    return err;
  }
  const auto & header = chunk.stream;
  out.samplerate = static_cast<int>(header.sample_rate);
  out.channels = header.channels;
  const std::size_t count = chunk.data.size() / sample_bytes;
  out.samples.resize(count);
  if (header.encoding == StreamHeader::ENCODING_PCM_F32LE) {
    std::memcpy(out.samples.data(), chunk.data.data(), chunk.data.size());
    swap_to_little_endian<float>(reinterpret_cast<uint8_t *>(out.samples.data()), count);
    return std::nullopt;
  }
  std::vector<int16_t> pcm(count);
  std::memcpy(pcm.data(), chunk.data.data(), chunk.data.size());
  swap_to_little_endian<int16_t>(reinterpret_cast<uint8_t *>(pcm.data()), count);
  convert_types(SFG_SHORT, SFG_FLOAT, pcm.data(), out.samples.data(), static_cast<int>(count));
  return std::nullopt;
}

std::optional<std::string> decode_sndfile(const std::vector<uint8_t> & data, DecodedAudio & out)
{
  VIO_SOUNDFILE_HANDLE vio;
  if (auto err = ropen_vio_from_vector(data, vio)) {
    return err;
  }
  out.samplerate = vio.fileh.samplerate();
  out.channels = vio.fileh.channels();
  if (out.channels <= 0 || out.samplerate <= 0) {
    return "chunk has no audio format";
  }
  // The frame count in the header may be unset (the writer was still open), so read to the end
  std::vector<float> buffer(static_cast<std::size_t>(DECODE_FRAMES) * out.channels);
  while (true) {
    const sf_count_t frames = vio.fileh.readf(buffer.data(), DECODE_FRAMES);
    if (frames <= 0) {
      break;
    }
    out.samples.insert(out.samples.end(), buffer.begin(),
      buffer.begin() + frames * out.channels);
  }
  return std::nullopt;
}

std::optional<std::string> encode_sndfile(
  const float * samples, std::size_t frames, int channels, int samplerate, int sf_format,
  std::vector<uint8_t> & out)
{
  std::vector<unsigned char> file_buffer;
  VIO_SOUNDFILE_HANDLE vio;
  if (auto err = wopen_vio_to_vector(file_buffer, vio, SFG_FLOAT, sf_format, channels,
      samplerate, static_cast<int>(frames)))
  {
    return err;
  }
  std::vector<float> copy(samples, samples + frames * channels);
  const int count = static_cast<int>(copy.size());
  const int written = sfg_write_convert(vio.fileh, SFG_FLOAT, SFG_FLOAT,
      reinterpret_cast<char *>(copy.data()), count);
  if (written != count) {
    return "cannot encode audio: wrote " + std::to_string(written) + " of " +
           std::to_string(count) + " samples";
  }
  // Close the file, so that it is complete: encoders such as FLAC's hold audio until then, and
  // a WAV file's header gets its final sizes
  vio.fileh = SndfileHandle();
  out.assign(file_buffer.data(), file_buffer.data() + vio.vio_data.length);
  return std::nullopt;
}

}  // namespace

std::optional<ChunkEncoding> parse_chunk_encoding(const std::string & name)
{
  if (name == "s16le") {
    return ChunkEncoding{StreamHeader::ENCODING_PCM_S16LE, 0};
  }
  if (name == "f32le") {
    return ChunkEncoding{StreamHeader::ENCODING_PCM_F32LE, 0};
  }
  if (name == "wav") {
    return ChunkEncoding{StreamHeader::ENCODING_SNDFILE, SF_FORMAT_WAV | SF_FORMAT_FLOAT};
  }
  if (name == "flac") {
    return ChunkEncoding{StreamHeader::ENCODING_SNDFILE, SF_FORMAT_FLAC | SF_FORMAT_PCM_16};
  }
  return std::nullopt;
}

ChunkEncoding declare_chunk_encoding_parameter(rclcpp::Node & node)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = "How the audio of the published chunks is encoded";
  descriptor.additional_constraints = std::string("One of ") + CHUNK_ENCODING_NAMES;
  descriptor.read_only = true;
  const std::string name = node.declare_parameter<std::string>("chunk_encoding", "s16le",
      descriptor);
  auto encoding = parse_chunk_encoding(name);
  if (!encoding) {
    throw std::invalid_argument("unknown chunk_encoding \"" + name + "\": use one of " +
            CHUNK_ENCODING_NAMES);
  }
  return *encoding;
}

std::optional<std::string> decode_chunk_audio(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  DecodedAudio & out)
{
  out.samplerate = 0;
  out.channels = 0;
  out.samples.clear();
  const uint8_t encoding = chunk.stream.encoding;
  if (encoding == StreamHeader::ENCODING_SNDFILE) {
    return decode_sndfile(chunk.data, out);
  }
  if (const std::size_t sample_bytes = raw_sample_bytes(encoding)) {
    return decode_raw(chunk, sample_bytes, out);
  }
  return "unknown audio encoding " + std::to_string(encoding);
}

std::optional<std::string> decode_chunk(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  ChunkEvent & out)
{
  const auto & header = chunk.stream;
  out.stream_id = header.uuid.uuid;
  out.end = header.sequence == StreamHeader::SEQUENCE_EOS;
  out.sequence = out.end ? 0 : header.sequence;
  out.handle = header.handle;
  out.description = header.description;
  out.stamp = rclcpp::Time(chunk.header.stamp);
  out.frame_id = chunk.header.frame_id;
  out.audio = DecodedAudio{};
  if (out.end) {
    return std::nullopt;
  }
  std::optional<std::string> err = decode_chunk_audio(chunk, out.audio);
  if (!err && (out.audio.samplerate <= 0 || out.audio.channels <= 0)) {
    err = "chunk has no audio format";
  }
  if (err) {
    out.audio = DecodedAudio{};
  }
  return err;
}

std::optional<std::string> chunk_audio_format(
  const audio2_stream_msgs::msg::AudioChunk & chunk,
  int & samplerate, int & channels)
{
  const uint8_t encoding = chunk.stream.encoding;
  if (encoding == StreamHeader::ENCODING_SNDFILE) {
    VIO_SOUNDFILE_HANDLE vio;
    if (auto err = ropen_vio_from_vector(chunk.data, vio)) {
      return err;
    }
    samplerate = vio.fileh.samplerate();
    channels = vio.fileh.channels();
    if (samplerate <= 0 || channels <= 0) {
      return "chunk has no audio format";
    }
    return std::nullopt;
  }
  if (const std::size_t sample_bytes = raw_sample_bytes(encoding)) {
    if (auto err = check_raw(chunk, sample_bytes)) {
      return err;
    }
    samplerate = static_cast<int>(chunk.stream.sample_rate);
    channels = chunk.stream.channels;
    return std::nullopt;
  }
  return "unknown audio encoding " + std::to_string(encoding);
}

std::optional<std::string> encode_chunk_audio(
  const float * samples, std::size_t frames, int channels, int samplerate,
  const ChunkEncoding & encoding, audio2_stream_msgs::msg::AudioChunk & chunk)
{
  if (channels <= 0 || channels > std::numeric_limits<uint16_t>::max() || samplerate <= 0) {
    return "cannot encode audio of " + std::to_string(channels) + " channels at " +
           std::to_string(samplerate) + " Hz";
  }
  auto & header = chunk.stream;
  header.encoding = encoding.encoding;
  header.sample_rate = static_cast<uint32_t>(samplerate);
  header.channels = static_cast<uint16_t>(channels);
  const std::size_t count = frames * static_cast<std::size_t>(channels);
  switch (encoding.encoding) {
    case StreamHeader::ENCODING_PCM_F32LE:
      chunk.data.resize(count * sizeof(float));
      std::memcpy(chunk.data.data(), samples, chunk.data.size());
      swap_to_little_endian<float>(chunk.data.data(), count);
      return std::nullopt;
    case StreamHeader::ENCODING_PCM_S16LE:
      chunk.data.resize(count * sizeof(int16_t));
      // Converted in a buffer of int16_t, since a byte vector's data need not be aligned for it
      {
        std::vector<int16_t> pcm(count);
        convert_types(SFG_FLOAT, SFG_SHORT, samples, pcm.data(), static_cast<int>(count));
        std::memcpy(chunk.data.data(), pcm.data(), chunk.data.size());
      }
      swap_to_little_endian<int16_t>(chunk.data.data(), count);
      return std::nullopt;
    case StreamHeader::ENCODING_SNDFILE:
      return encode_sndfile(samples, frames, channels, samplerate, encoding.sf_format, chunk.data);
    default:
      return "unknown audio encoding " + std::to_string(encoding.encoding);
  }
}

}  // namespace audio2_stream
