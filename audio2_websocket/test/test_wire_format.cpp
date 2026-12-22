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

// Tests of the websocket transport's wire format and endpoints

#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "endpoint.hpp"
#include "wire_format.hpp"

using audio2_stream::ChunkEvent;
using audio2_websocket::decode_message;
using audio2_websocket::encode_message;
using audio2_websocket::Endpoint;
using audio2_websocket::parse_endpoint;
using audio2_websocket::SampleEncoding;

namespace
{

ChunkEvent audio_chunk()
{
  ChunkEvent chunk;
  for (uint8_t i = 0; i < chunk.stream_id.size(); ++i) {
    chunk.stream_id[i] = static_cast<uint8_t>(i + 1);
  }
  chunk.sequence = 7;
  chunk.handle = 3;
  chunk.description = "microphone";
  chunk.frame_id = "mic_link";
  chunk.stamp = rclcpp::Time(1700000000123456789LL, RCL_ROS_TIME);
  chunk.audio.samplerate = 16000;
  chunk.audio.channels = 2;
  chunk.audio.samples = {0.0f, 0.5f, -0.5f, 0.25f, 1.0f, -1.0f};
  return chunk;
}

const rclcpp::Time NOW(42, 0, RCL_ROS_TIME);

}  // namespace

TEST(WireFormat, AudioRoundTrips)
{
  for (const auto encoding : {SampleEncoding::S16LE, SampleEncoding::F32LE}) {
    const ChunkEvent sent = audio_chunk();
    std::string message;
    ASSERT_FALSE(encode_message(sent, encoding, message));
    const std::size_t sample_bytes = encoding == SampleEncoding::F32LE ? 4 : 2;
    EXPECT_EQ(message.size(), audio2_websocket::HEADER_BYTES + 10 + 8 + 6 * sample_bytes);
    EXPECT_EQ(message.substr(0, 4), "A2CH");

    ChunkEvent received;
    ASSERT_FALSE(decode_message(message, NOW, received));
    EXPECT_EQ(received.stream_id, sent.stream_id);
    EXPECT_EQ(received.sequence, 7u);
    EXPECT_FALSE(received.end);
    EXPECT_EQ(received.handle, 3);
    EXPECT_EQ(received.description, "microphone");
    EXPECT_EQ(received.frame_id, "mic_link");
    EXPECT_EQ(received.stamp.nanoseconds(), sent.stamp.nanoseconds());
    EXPECT_EQ(received.audio.samplerate, 16000);
    EXPECT_EQ(received.audio.channels, 2);
    ASSERT_EQ(received.audio.samples.size(), sent.audio.samples.size());
    for (std::size_t i = 0; i < sent.audio.samples.size(); ++i) {
      EXPECT_NEAR(received.audio.samples[i], sent.audio.samples[i], 1.0 / 16384) << i;
    }
  }
}

TEST(WireFormat, EndHasNoAudio)
{
  ChunkEvent sent = audio_chunk();
  sent.end = true;
  sent.audio = {};
  std::string message;
  ASSERT_FALSE(encode_message(sent, SampleEncoding::S16LE, message));
  EXPECT_EQ(message.size(), audio2_websocket::HEADER_BYTES + 10 + 8);
  ChunkEvent received;
  ASSERT_FALSE(decode_message(message, NOW, received));
  EXPECT_TRUE(received.end);
  EXPECT_EQ(received.sequence, 0u);
  EXPECT_EQ(received.stream_id, sent.stream_id);
  EXPECT_TRUE(received.audio.samples.empty());
}

TEST(WireFormat, UnknownStampIsNow)
{
  ChunkEvent sent = audio_chunk();
  sent.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
  std::string message;
  ASSERT_FALSE(encode_message(sent, SampleEncoding::S16LE, message));
  ChunkEvent received;
  ASSERT_FALSE(decode_message(message, NOW, received));
  EXPECT_EQ(received.stamp.nanoseconds(), NOW.nanoseconds());
}

TEST(WireFormat, AudioWithoutFormatIsRefused)
{
  ChunkEvent sent = audio_chunk();
  sent.audio.samplerate = 0;
  std::string message;
  EXPECT_TRUE(encode_message(sent, SampleEncoding::S16LE, message));
}

TEST(WireFormat, BadMessagesAreRefused)
{
  std::string good;
  ASSERT_FALSE(encode_message(audio_chunk(), SampleEncoding::S16LE, good));
  ChunkEvent chunk;
  EXPECT_TRUE(decode_message("", NOW, chunk));
  EXPECT_TRUE(decode_message(good.substr(0, 20), NOW, chunk)) << "shorter than the header";

  std::string bad = good;
  bad[0] = 'X';
  EXPECT_TRUE(decode_message(bad, NOW, chunk)) << "magic";
  bad = good;
  bad[4] = 2;
  EXPECT_TRUE(decode_message(bad, NOW, chunk)) << "version";
  bad = good;
  bad[7] = 9;
  EXPECT_TRUE(decode_message(bad, NOW, chunk)) << "encoding";
  bad = good;
  bad[32] = 0;
  bad[33] = 0;
  EXPECT_TRUE(decode_message(bad, NOW, chunk)) << "no channels";
  bad = good;
  bad.pop_back();
  EXPECT_TRUE(decode_message(bad, NOW, chunk)) << "a partial frame";
  bad = good;
  bad[34] = static_cast<char>(0xFF);
  bad[35] = static_cast<char>(0xFF);
  EXPECT_TRUE(decode_message(bad, NOW, chunk)) << "a description longer than the message";
}

TEST(WireFormat, SampleEncodingNames)
{
  EXPECT_EQ(audio2_websocket::parse_sample_encoding("s16le"), SampleEncoding::S16LE);
  EXPECT_EQ(audio2_websocket::parse_sample_encoding("F32LE"), SampleEncoding::F32LE);
  EXPECT_FALSE(audio2_websocket::parse_sample_encoding("flac"));
}

TEST(Endpoint, Connections)
{
  Endpoint endpoint;
  ASSERT_FALSE(parse_endpoint("ws://robot.local:8765/speech?token=abc", endpoint));
  EXPECT_FALSE(endpoint.serve);
  EXPECT_EQ(endpoint.host, "robot.local");
  EXPECT_EQ(endpoint.port, 8765);
  EXPECT_EQ(endpoint.path, "/speech");
  EXPECT_EQ(endpoint.query, "token=abc");
  EXPECT_EQ(endpoint.url(), "ws://robot.local:8765/speech?token=abc");

  ASSERT_FALSE(parse_endpoint("ws://10.0.0.2", endpoint));
  EXPECT_EQ(endpoint.port, 80);
  EXPECT_EQ(endpoint.path, "/");

  ASSERT_FALSE(parse_endpoint("ws://[::1]:9000/a", endpoint));
  EXPECT_EQ(endpoint.host, "::1");
  EXPECT_EQ(endpoint.url(), "ws://[::1]:9000/a");
}

TEST(Endpoint, Servers)
{
  Endpoint endpoint;
  ASSERT_FALSE(parse_endpoint("serve://:8765/speech", endpoint));
  EXPECT_TRUE(endpoint.serve);
  EXPECT_EQ(endpoint.host, "127.0.0.1");
  EXPECT_EQ(endpoint.port, 8765);
  EXPECT_EQ(endpoint.path, "/speech");
  EXPECT_EQ(endpoint.address(), "127.0.0.1:8765");

  ASSERT_FALSE(parse_endpoint("serve://0.0.0.0:8765", endpoint));
  EXPECT_EQ(endpoint.host, "0.0.0.0");
  EXPECT_EQ(endpoint.path, "/");
}

TEST(Endpoint, BadEndpointsAreRefused)
{
  Endpoint endpoint;
  for (const char * text : {"capture_audio_chunks", "http://host:80/", "ws://:80/", "ws://h:0/",
      "ws://h:65536/", "ws://h:8a/", "serve://:/x", "serve://host/x", "serve://:80/x?a=1",
      "ws://[::1/x"})
  {
    EXPECT_TRUE(parse_endpoint(text, endpoint)) << text;
  }
}

TEST(Endpoint, QueryValues)
{
  EXPECT_EQ(audio2_websocket::query_value("a=1&token=xyz&b", "token"), "xyz");
  EXPECT_EQ(audio2_websocket::query_value("a=1&b", "b"), "");
  EXPECT_FALSE(audio2_websocket::query_value("a=1&tokens=2", "token"));
  EXPECT_FALSE(audio2_websocket::query_value("", "token"));
}
