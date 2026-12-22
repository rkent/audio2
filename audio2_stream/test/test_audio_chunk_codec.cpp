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


// Encoding and decoding of the audio of AudioChunk messages (chunk_codec.hpp), which every node
// that publishes or receives chunks uses.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/chunk_qos.hpp"
#include "audio2_stream/config.hpp"
#include "rclcpp/rclcpp.hpp"

using audio2_stream::ChunkEncoding;
using audio2_stream::DecodedAudio;
using audio2_stream_msgs::msg::AudioChunk;
using audio2_stream_msgs::msg::StreamHeader;

namespace
{

struct CodecCase
{
  std::string name;
  ChunkEncoding encoding;
  int channels;
  int samplerate;
  int frames;
  float tolerance;  // largest allowed per-sample error; 0 means exact
};

// A sine wave per channel, at different frequencies so channel order errors show up
std::vector<float> make_samples(int channels, int samplerate, int frames)
{
  std::vector<float> samples(static_cast<size_t>(frames) * channels);
  for (int f = 0; f < frames; ++f) {
    for (int c = 0; c < channels; ++c) {
      double freq = 440.0 * (c + 1);
      samples[static_cast<size_t>(f) * channels + c] =
        static_cast<float>(0.5 * std::sin(2.0 * M_PI * freq * f / samplerate));
    }
  }
  return samples;
}

class AudioChunkCodec : public ::testing::TestWithParam<CodecCase> {};

constexpr ChunkEncoding S16{StreamHeader::ENCODING_PCM_S16LE, 0};
constexpr ChunkEncoding F32{StreamHeader::ENCODING_PCM_F32LE, 0};
ChunkEncoding sndfile(int sf_format) {return {StreamHeader::ENCODING_SNDFILE, sf_format};}

}  // namespace

TEST_P(AudioChunkCodec, RoundTripPreservesSamples)
{
  const CodecCase & tc = GetParam();
  const auto original = make_samples(tc.channels, tc.samplerate, tc.frames);

  AudioChunk chunk;
  auto err = audio2_stream::encode_chunk_audio(original.data(), tc.frames, tc.channels,
      tc.samplerate, tc.encoding, chunk);
  ASSERT_FALSE(err.has_value()) << *err;
  ASSERT_FALSE(chunk.data.empty());
  EXPECT_EQ(chunk.stream.encoding, tc.encoding.encoding);
  EXPECT_EQ(chunk.stream.sample_rate, static_cast<uint32_t>(tc.samplerate));
  EXPECT_EQ(chunk.stream.channels, tc.channels);

  int samplerate = 0;
  int channels = 0;
  err = audio2_stream::chunk_audio_format(chunk, samplerate, channels);
  ASSERT_FALSE(err.has_value()) << *err;
  EXPECT_EQ(samplerate, tc.samplerate);
  EXPECT_EQ(channels, tc.channels);

  DecodedAudio decoded;
  err = audio2_stream::decode_chunk_audio(chunk, decoded);
  ASSERT_FALSE(err.has_value()) << *err;
  EXPECT_EQ(decoded.channels, tc.channels);
  EXPECT_EQ(decoded.samplerate, tc.samplerate);
  ASSERT_EQ(decoded.samples.size(), original.size());
  float max_error = 0.0f;
  for (size_t i = 0; i < original.size(); ++i) {
    max_error = std::max(max_error, std::fabs(decoded.samples[i] - original[i]));
  }
  if (tc.tolerance == 0.0f) {
    EXPECT_EQ(std::memcmp(decoded.samples.data(), original.data(),
      original.size() * sizeof(float)), 0) << "max error " << max_error;
  } else {
    EXPECT_LE(max_error, tc.tolerance);
  }
}

INSTANTIATE_TEST_SUITE_P(
  Formats, AudioChunkCodec,
  ::testing::Values(
    // The nodes' default (chunk_encoding s16le), at the default chunk size: within one
    // quantization step
    CodecCase{"S16Stereo", S16, 2, 48000, STREAM_QUEUE_FRAMES, 1.0f / 32768},
    CodecCase{"S16Mono", S16, 1, 16000, STREAM_QUEUE_FRAMES, 1.0f / 32768},
    CodecCase{"S16LargeChunk", S16, 2, 44100, 4800, 1.0f / 32768},
    CodecCase{"F32Stereo", F32, 2, 48000, STREAM_QUEUE_FRAMES, 0.0f},
    CodecCase{"F32Mono", F32, 1, 24000, STREAM_QUEUE_FRAMES, 0.0f},
    // Sound files (chunk_encoding wav and flac, and others libsndfile writes)
    CodecCase{"WavFloat", sndfile(SF_FORMAT_WAV | SF_FORMAT_FLOAT), 2, 48000,
      STREAM_QUEUE_FRAMES, 0.0f},
    CodecCase{"WavFloat64", sndfile(SF_FORMAT_WAV | SF_FORMAT_DOUBLE), 2, 48000,
      STREAM_QUEUE_FRAMES, 0.0f},
    CodecCase{"WavPcm16", sndfile(SF_FORMAT_WAV | SF_FORMAT_PCM_16), 2, 48000,
      STREAM_QUEUE_FRAMES, 1.0f / 32768},
    CodecCase{"WavPcm32", sndfile(SF_FORMAT_WAV | SF_FORMAT_PCM_32), 2, 48000,
      STREAM_QUEUE_FRAMES, 1e-6f},
    CodecCase{"Flac", sndfile(SF_FORMAT_FLAC | SF_FORMAT_PCM_16), 2, 48000,
      STREAM_QUEUE_FRAMES, 1.0f / 32768},
    // Many channels: the float WAV header grows by 8 bytes a channel
    CodecCase{"WavFloat8Channels", sndfile(SF_FORMAT_WAV | SF_FORMAT_FLOAT), 8, 16000,
      STREAM_QUEUE_FRAMES, 0.0f},
    CodecCase{"WavFloat16Channels", sndfile(SF_FORMAT_WAV | SF_FORMAT_FLOAT), 16, 16000,
      STREAM_QUEUE_FRAMES, 0.0f},
    CodecCase{"WavFloat64Channels", sndfile(SF_FORMAT_WAV | SF_FORMAT_FLOAT), 64, 16000, 1,
      0.0f},
    CodecCase{"Flac8Channels", sndfile(SF_FORMAT_FLAC | SF_FORMAT_PCM_16), 8, 16000,
      STREAM_QUEUE_FRAMES, 1.0f / 32768},
    CodecCase{"S16With16Channels", S16, 16, 16000, STREAM_QUEUE_FRAMES, 1.0f / 32768}),
  [](const ::testing::TestParamInfo<CodecCase> & info) {return info.param.name;});

// The raw encodings are little-endian, whatever the computer, so other programs can read them
TEST(AudioChunkCodecLayout, RawSamplesAreLittleEndian)
{
  const std::vector<float> samples = {0.5f, -0.25f};
  AudioChunk s16;
  ASSERT_FALSE(audio2_stream::encode_chunk_audio(samples.data(), 2, 1, 16000, S16, s16));
  // 0.5 and -0.25 of full scale (32768): 0x4000 and 0xE000
  EXPECT_EQ(s16.data, (std::vector<uint8_t>{0x00, 0x40, 0x00, 0xE0}));

  AudioChunk f32;
  ASSERT_FALSE(audio2_stream::encode_chunk_audio(samples.data(), 1, 2, 16000, F32, f32));
  // 0.5f is 0x3F000000 and -0.25f is 0xBE800000
  EXPECT_EQ(f32.data, (std::vector<uint8_t>{0, 0, 0, 0x3F, 0, 0, 0x80, 0xBE}));
}

TEST(AudioChunkCodecLayout, FullScaleS16Clamps)
{
  const std::vector<float> samples = {1.0f, -1.0f, 2.0f};
  AudioChunk chunk;
  ASSERT_FALSE(audio2_stream::encode_chunk_audio(samples.data(), 3, 1, 16000, S16, chunk));
  EXPECT_EQ(chunk.data, (std::vector<uint8_t>{0xFF, 0x7F, 0x00, 0x80, 0xFF, 0x7F}));
}

TEST(AudioChunkCodecErrors, RawChunkNeedsItsFormat)
{
  AudioChunk chunk;
  chunk.stream.encoding = StreamHeader::ENCODING_PCM_S16LE;
  chunk.data = {0, 0, 0, 0};
  DecodedAudio audio;
  auto err = audio2_stream::decode_chunk_audio(chunk, audio);
  ASSERT_TRUE(err.has_value());
  EXPECT_NE(err->find("no sample rate or channel count"), std::string::npos) << *err;

  // Six bytes are not whole frames of two 16-bit channels
  chunk.stream.sample_rate = 16000;
  chunk.stream.channels = 2;
  chunk.data = {0, 0, 0, 0, 0, 0};
  err = audio2_stream::decode_chunk_audio(chunk, audio);
  ASSERT_TRUE(err.has_value());
  EXPECT_NE(err->find("not whole frames"), std::string::npos) << *err;
  int samplerate = 0;
  int channels = 0;
  EXPECT_TRUE(audio2_stream::chunk_audio_format(chunk, samplerate, channels).has_value());
}

TEST(AudioChunkCodecErrors, UnknownEncodingRejected)
{
  AudioChunk chunk;
  chunk.stream.encoding = 99;
  chunk.stream.sample_rate = 16000;
  chunk.stream.channels = 1;
  chunk.data = {0, 0};
  DecodedAudio audio;
  auto err = audio2_stream::decode_chunk_audio(chunk, audio);
  ASSERT_TRUE(err.has_value());
  EXPECT_EQ(*err, "unknown audio encoding 99");

  const std::vector<float> samples = {0.0f};
  ChunkEncoding unknown{99, 0};
  EXPECT_TRUE(audio2_stream::encode_chunk_audio(samples.data(), 1, 1, 16000, unknown, chunk));
}

TEST(AudioChunkCodecErrors, SndfileChunkMustBeASoundFile)
{
  AudioChunk chunk;
  chunk.stream.encoding = StreamHeader::ENCODING_SNDFILE;
  chunk.data = {1, 2, 3, 4};
  DecodedAudio audio;
  EXPECT_TRUE(audio2_stream::decode_chunk_audio(chunk, audio).has_value());
}

// FLAC holds at most 8 channels: encoding more is an error, not a damaged chunk
TEST(AudioChunkCodecErrors, FlacOverEightChannelsRejected)
{
  const int channels = 16;
  const auto samples = make_samples(channels, 16000, STREAM_QUEUE_FRAMES);
  AudioChunk chunk;
  auto err = audio2_stream::encode_chunk_audio(samples.data(), STREAM_QUEUE_FRAMES, channels,
      16000, sndfile(SF_FORMAT_FLAC | SF_FORMAT_PCM_16), chunk);
  EXPECT_TRUE(err.has_value());
}

TEST(AudioChunkEncodingNames, ParsedToEncodings)
{
  EXPECT_EQ(audio2_stream::parse_chunk_encoding("s16le")->encoding,
    StreamHeader::ENCODING_PCM_S16LE);
  EXPECT_EQ(audio2_stream::parse_chunk_encoding("f32le")->encoding,
    StreamHeader::ENCODING_PCM_F32LE);
  auto wav = audio2_stream::parse_chunk_encoding("wav");
  EXPECT_EQ(wav->encoding, StreamHeader::ENCODING_SNDFILE);
  EXPECT_EQ(wav->sf_format, SF_FORMAT_WAV | SF_FORMAT_FLOAT);
  auto flac = audio2_stream::parse_chunk_encoding("flac");
  EXPECT_EQ(flac->encoding, StreamHeader::ENCODING_SNDFILE);
  EXPECT_EQ(flac->sf_format, SF_FORMAT_FLAC | SF_FORMAT_PCM_16);
  EXPECT_FALSE(audio2_stream::parse_chunk_encoding("mp3").has_value());
  EXPECT_FALSE(audio2_stream::parse_chunk_encoding("").has_value());
}

TEST(AudioChunkEncodingNames, ParameterRejectsUnknownName)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"chunk_encoding", "mp3"}});
  rclcpp::Node bad("chunk_encoding_bad", options);
  EXPECT_THROW(audio2_stream::declare_chunk_encoding_parameter(bad), std::invalid_argument);

  rclcpp::Node good("chunk_encoding_default");
  EXPECT_EQ(audio2_stream::declare_chunk_encoding_parameter(good).encoding,
    StreamHeader::ENCODING_PCM_S16LE);
  rclcpp::shutdown();
}

// The chunk_qos_* parameters give the QoS of the chunk topics, and refuse values they do not take
TEST(ChunkQos, MakeAndParameters)
{
  std::string error;
  auto qos = audio2_stream::make_chunk_qos("best_effort", 5, error);
  ASSERT_TRUE(qos.has_value()) << error;
  EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(qos->depth(), 5u);
  qos = audio2_stream::make_chunk_qos("reliable", 1, error);
  ASSERT_TRUE(qos.has_value()) << error;
  EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_FALSE(audio2_stream::make_chunk_qos("lossy", 5, error).has_value());
  EXPECT_NE(error.find("best_effort"), std::string::npos) << error;
  EXPECT_FALSE(audio2_stream::make_chunk_qos("reliable", 0, error).has_value());
  EXPECT_NE(error.find("at least 1"), std::string::npos) << error;

  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  rclcpp::Node defaults("chunk_qos_default");
  qos = audio2_stream::declare_chunk_qos_parameters(defaults);
  EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(qos->depth(), static_cast<std::size_t>(AUDIO_CHUNK_QOS));
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"chunk_qos_depth", 0}});
  rclcpp::Node bad("chunk_qos_bad", options);
  EXPECT_THROW(audio2_stream::declare_chunk_qos_parameters(bad), std::invalid_argument);
  rclcpp::shutdown();
}

// decode_chunk() carries a message's stream and header into the event, with its audio decoded
TEST(DecodeChunk, CarriesHeaderAndAudio)
{
  AudioChunk chunk;
  for (std::size_t i = 0; i < chunk.stream.uuid.uuid.size(); ++i) {
    chunk.stream.uuid.uuid[i] = static_cast<uint8_t>(i + 1);
  }
  chunk.stream.sequence = 7;
  chunk.stream.handle = StreamHeader::HANDLE_QUEUE;
  chunk.stream.description = "mic";
  chunk.header.stamp.sec = 12;
  chunk.header.stamp.nanosec = 500;
  chunk.header.frame_id = "mic_link";
  const auto samples = make_samples(2, 16000, 160);
  ASSERT_FALSE(audio2_stream::encode_chunk_audio(samples.data(), 160, 2, 16000, F32, chunk));

  audio2_stream::ChunkEvent event;
  auto err = audio2_stream::decode_chunk(chunk, event);
  ASSERT_FALSE(err.has_value()) << *err;
  EXPECT_EQ(event.stream_id, chunk.stream.uuid.uuid);
  EXPECT_EQ(event.sequence, 7u);
  EXPECT_FALSE(event.end);
  EXPECT_EQ(event.handle, StreamHeader::HANDLE_QUEUE);
  EXPECT_EQ(event.description, "mic");
  EXPECT_EQ(event.stamp.nanoseconds(), 12'000'000'500);
  EXPECT_EQ(event.stamp.get_clock_type(), RCL_ROS_TIME);
  EXPECT_EQ(event.frame_id, "mic_link");
  EXPECT_EQ(event.audio.samplerate, 16000);
  EXPECT_EQ(event.audio.channels, 2);
  EXPECT_EQ(event.audio.samples, samples);
}

TEST(DecodeChunk, EndOfStreamHasNoAudio)
{
  AudioChunk chunk;
  chunk.stream.sequence = StreamHeader::SEQUENCE_EOS;
  chunk.stream.description = "mic";
  audio2_stream::ChunkEvent event;
  event.audio.samplerate = 1;  // Cleared
  ASSERT_FALSE(audio2_stream::decode_chunk(chunk, event).has_value());
  EXPECT_TRUE(event.end);
  EXPECT_EQ(event.sequence, 0u);
  EXPECT_EQ(event.description, "mic");
  EXPECT_EQ(event.audio.samplerate, 0);
  EXPECT_TRUE(event.audio.samples.empty());
}

TEST(DecodeChunk, ErrorKeepsTheHeader)
{
  AudioChunk chunk;
  chunk.stream.sequence = 3;
  chunk.stream.description = "mic";
  chunk.stream.encoding = 99;
  chunk.data = {1, 2, 3, 4};
  audio2_stream::ChunkEvent event;
  auto err = audio2_stream::decode_chunk(chunk, event);
  ASSERT_TRUE(err.has_value());
  EXPECT_EQ(*err, "unknown audio encoding 99");
  // The rest of the event names the chunk
  EXPECT_EQ(event.sequence, 3u);
  EXPECT_EQ(event.description, "mic");
  EXPECT_TRUE(event.audio.samples.empty());

  // Raw audio with no format in the header
  chunk.stream.encoding = StreamHeader::ENCODING_PCM_S16LE;
  chunk.stream.sample_rate = 0;
  EXPECT_TRUE(audio2_stream::decode_chunk(chunk, event).has_value());
}

namespace
{

audio2_stream::ChunkEvent sequenced(uint32_t sequence, int samplerate, int channels, int frames)
{
  audio2_stream::ChunkEvent chunk;
  chunk.sequence = sequence;
  chunk.audio.samplerate = samplerate;
  chunk.audio.channels = channels;
  chunk.audio.samples.assign(static_cast<std::size_t>(frames) * channels, 0.0f);
  return chunk;
}

}  // namespace

TEST(ChunkSequence, FirstChunkIsNeverStaleOrAGap)
{
  audio2_stream::ChunkSequence sequence;
  EXPECT_FALSE(sequence.started());
  auto next = sequence.next(sequenced(9, 16000, 1, 160), 10.0);
  EXPECT_FALSE(next.stale);
  EXPECT_EQ(next.lost, 0u);
  EXPECT_TRUE(sequence.started());
  next = sequence.next(sequenced(10, 16000, 1, 160), 10.0);
  EXPECT_FALSE(next.stale);
  EXPECT_EQ(next.lost, 0u);
}

TEST(ChunkSequence, RepeatedAndLateChunksAreStale)
{
  audio2_stream::ChunkSequence sequence;
  sequence.next(sequenced(1, 16000, 1, 160), 10.0);
  sequence.next(sequenced(3, 16000, 1, 160), 10.0);
  EXPECT_TRUE(sequence.next(sequenced(3, 16000, 1, 160), 10.0).stale);
  EXPECT_TRUE(sequence.next(sequenced(2, 16000, 1, 160), 10.0).stale);
  // A stale chunk is not recorded: the next one in order follows 3
  auto next = sequence.next(sequenced(4, 16000, 1, 160), 10.0);
  EXPECT_FALSE(next.stale);
  EXPECT_EQ(next.lost, 0u);
}

TEST(ChunkSequence, GapIsLostChunksInThePreviousFormat)
{
  audio2_stream::ChunkSequence sequence;
  sequence.next(sequenced(1, 48000, 2, 480), 10.0);
  // Chunks 2 to 4 lost; this one has a new format
  auto next = sequence.next(sequenced(5, 16000, 1, 160), 10.0);
  EXPECT_FALSE(next.stale);
  EXPECT_EQ(next.lost, 3u);
  EXPECT_EQ(next.gap_frames, 3u * 480u);
  EXPECT_EQ(next.gap_samplerate, 48000);
  EXPECT_EQ(next.gap_channels, 2);
}

TEST(ChunkSequence, GapIsCapped)
{
  audio2_stream::ChunkSequence sequence;
  sequence.next(sequenced(1, 16000, 1, 1600), 0.5);
  auto next = sequence.next(sequenced(1000, 16000, 1, 1600), 0.5);
  EXPECT_EQ(next.lost, 998u);
  EXPECT_EQ(next.gap_frames, 8000u);
}
