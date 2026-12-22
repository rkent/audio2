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

// Tests of the websocket transport, loaded by pluginlib, between its servers and connections on
// this computer

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/AudioTransportRegistry.hpp"
#include "ixwebsocket/IXGetFreePort.h"
#include "ixwebsocket/IXNetSystem.h"
#include "ixwebsocket/IXWebSocket.h"
#include "rclcpp/rclcpp.hpp"

using audio2_stream::AudioTransport;
using audio2_stream::AudioTransportRegistry;
using audio2_stream::ChunkEvent;
using audio2_stream::ChunkListener;
using audio2_stream::ChunkWriter;
using namespace std::chrono_literals;

namespace
{

// The chunks a listener receives
class Collector
{
public:
  audio2_stream::ChunkCallback callback()
  {
    return [this](ChunkEvent chunk) {
             std::lock_guard<std::mutex> lock(mutex_);
             chunks_.push_back(std::move(chunk));
             cv_.notify_all();
           };
  }

  // Wait until condition holds of the chunks, or timeout
  bool wait(
    const std::function<bool(const std::vector<ChunkEvent> &)> & condition,
    std::chrono::milliseconds timeout = 10s)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [&]() {return condition(chunks_);});
  }

  std::vector<ChunkEvent> chunks()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return chunks_;
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<ChunkEvent> chunks_;
};

ChunkEvent make_chunk(uint8_t stream, uint32_t sequence, bool end = false)
{
  ChunkEvent chunk;
  chunk.stream_id.fill(stream);
  chunk.sequence = sequence;
  chunk.end = end;
  chunk.description = "websocket test";
  chunk.stamp = rclcpp::Time(1, 0, RCL_ROS_TIME);
  if (!end) {
    chunk.audio.samplerate = 16000;
    chunk.audio.channels = 1;
    for (int i = 0; i < 320; ++i) {
      chunk.audio.samples.push_back(static_cast<float>(sequence) / 100.0f);
    }
  }
  return chunk;
}

constexpr uint8_t PROBE = 0xAA;
constexpr uint8_t STREAM = 0x11;

bool has_end_of(const std::vector<ChunkEvent> & chunks, uint8_t stream)
{
  for (const auto & chunk : chunks) {
    if (chunk.end && chunk.stream_id[0] == stream) {
      return true;
    }
  }
  return false;
}

// Write probe chunks until the listener has one: until the connection between them is up
void wait_until_connected(ChunkWriter & writer, Collector & collector)
{
  for (uint32_t sequence = 1; sequence < 500; ++sequence) {
    ASSERT_FALSE(writer.write(make_chunk(PROBE, sequence)));
    if (collector.wait([](const auto & chunks) {return !chunks.empty();}, 20ms)) {
      return;
    }
  }
  FAIL() << "the writer never reached the listener";
}

// Send a stream of five chunks and its end, and check that the listener receives it whole
void check_stream(ChunkWriter & writer, Collector & collector)
{
  for (uint32_t sequence = 1; sequence <= 5; ++sequence) {
    ASSERT_FALSE(writer.write(make_chunk(STREAM, sequence)));
  }
  ASSERT_FALSE(writer.write(make_chunk(STREAM, 0, true)));
  ASSERT_TRUE(collector.wait([](const auto & chunks) {return has_end_of(chunks, STREAM);}));
  std::vector<ChunkEvent> stream;
  for (auto & chunk : collector.chunks()) {
    if (chunk.stream_id[0] == STREAM) {
      stream.push_back(std::move(chunk));
    }
  }
  ASSERT_EQ(stream.size(), 6u);
  for (uint32_t i = 0; i < 5; ++i) {
    const auto & chunk = stream[i];
    EXPECT_EQ(chunk.sequence, i + 1);
    EXPECT_FALSE(chunk.end);
    EXPECT_EQ(chunk.description, "websocket test");
    EXPECT_EQ(chunk.audio.samplerate, 16000);
    EXPECT_EQ(chunk.audio.channels, 1);
    ASSERT_EQ(chunk.audio.samples.size(), 320u);
    EXPECT_NEAR(chunk.audio.samples[0], (i + 1) / 100.0, 1.0 / 16384);
  }
  EXPECT_TRUE(stream[5].end);
}

// A plain WebSocket client, to see what a server lets in
class RawClient
{
public:
  explicit RawClient(const std::string & url)
  {
    socket_.setUrl(url);
    socket_.disableAutomaticReconnection();
    socket_.setOnMessageCallback([this](const ix::WebSocketMessagePtr & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (msg->type == ix::WebSocketMessageType::Open) {
          opened_ = true;
        } else if (msg->type == ix::WebSocketMessageType::Close) {
          closed_ = true;
          close_code_ = msg->closeInfo.code;
        }
        cv_.notify_all();
      });
    socket_.start();
  }
  ~RawClient() {socket_.stop();}

  // The close code the server gave, or 0 if it kept the connection open for a while
  uint16_t close_code()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_for(lock, 5s, [this]() {return opened_ || closed_;});
    cv_.wait_for(lock, 500ms, [this]() {return closed_;});
    return closed_ ? close_code_ : 0;
  }

  bool opened()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return opened_;
  }

private:
  ix::WebSocket socket_;
  std::mutex mutex_;
  std::condition_variable cv_;
  bool opened_ = false;
  bool closed_ = false;
  uint16_t close_code_ = 0;
};

}  // namespace

class WebSocketTransportTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    ix::initNetSystem();
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  // The websocket transport, through pluginlib, of a node with these parameters
  std::shared_ptr<AudioTransport> transport(
    const std::vector<rclcpp::Parameter> & parameters = {})
  {
    node_ = std::make_shared<rclcpp::Node>("websocket_transport_test",
        rclcpp::NodeOptions().parameter_overrides(parameters));
    registry_ = std::make_unique<AudioTransportRegistry>(*node_);
    std::string error;
    auto found = registry_->get("websocket", error);
    EXPECT_NE(found, nullptr) << error;
    return found;
  }

  std::string port() const {return std::to_string(port_);}

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<AudioTransportRegistry> registry_;
  int port_ = ix::getFreePort();
};

TEST_F(WebSocketTransportTest, ServedPathTakesAConnectionsStream)
{
  auto websocket = transport();
  ASSERT_TRUE(websocket);
  Collector collector;
  std::unique_ptr<ChunkListener> listener;
  ASSERT_FALSE(websocket->listen("serve://127.0.0.1:" + port() + "/speech",
    collector.callback(), listener));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(websocket->open_writer("ws://127.0.0.1:" + port() + "/speech", writer));
  wait_until_connected(*writer, collector);
  check_stream(*writer, collector);
}

TEST_F(WebSocketTransportTest, ConnectionHoldsChunksWhileItConnects)
{
  auto websocket = transport();
  ASSERT_TRUE(websocket);
  Collector collector;
  std::unique_ptr<ChunkListener> listener;
  ASSERT_FALSE(websocket->listen("serve://:" + port() + "/early", collector.callback(),
    listener));
  // Written at once, before the connection is up, as a node's first stream is
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(websocket->open_writer("ws://127.0.0.1:" + port() + "/early", writer));
  check_stream(*writer, collector);
}

TEST_F(WebSocketTransportTest, ServedWriterSendsToConnections)
{
  auto websocket = transport({rclcpp::Parameter("websocket.encoding", "f32le")});
  ASSERT_TRUE(websocket);
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(websocket->open_writer("serve://:" + port() + "/out", writer));
  Collector collector;
  std::unique_ptr<ChunkListener> listener;
  ASSERT_FALSE(websocket->listen("ws://127.0.0.1:" + port() + "/out", collector.callback(),
    listener));
  wait_until_connected(*writer, collector);
  check_stream(*writer, collector);

  // A new writer for the next stream uses the same server, and the connection stays up
  std::unique_ptr<ChunkWriter> next;
  ASSERT_FALSE(websocket->open_writer("serve://:" + port() + "/out", next));
  ASSERT_FALSE(next->write(make_chunk(0x22, 1)));
  EXPECT_TRUE(collector.wait([](const auto & chunks) {
      return !chunks.empty() && chunks.back().stream_id[0] == 0x22;
    }));
}

TEST_F(WebSocketTransportTest, ServerTakesOnlyItsPathsAndToken)
{
  auto websocket = transport({rclcpp::Parameter("websocket.token", "secret")});
  ASSERT_TRUE(websocket);
  Collector collector;
  std::unique_ptr<ChunkListener> listener;
  ASSERT_FALSE(websocket->listen("serve://:" + port() + "/in", collector.callback(), listener));
  const std::string base = "ws://127.0.0.1:" + port();
  {
    RawClient no_token(base + "/in");
    EXPECT_EQ(no_token.close_code(), 1008);
  }
  {
    RawClient wrong_token(base + "/in?token=guess");
    EXPECT_EQ(wrong_token.close_code(), 1008);
  }
  {
    RawClient other_path(base + "/other?token=secret");
    EXPECT_EQ(other_path.close_code(), 1008);
  }
  {
    RawClient good(base + "/in?token=secret");
    EXPECT_EQ(good.close_code(), 0);
    EXPECT_TRUE(good.opened());
  }
  // The transport's own connections add the token
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(websocket->open_writer(base + "/in", writer));
  wait_until_connected(*writer, collector);
}

TEST_F(WebSocketTransportTest, ListenerStopsAtDestruction)
{
  auto websocket = transport();
  ASSERT_TRUE(websocket);
  Collector collector;
  std::unique_ptr<ChunkListener> listener;
  ASSERT_FALSE(websocket->listen("serve://:" + port() + "/a", collector.callback(), listener));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(websocket->open_writer("ws://127.0.0.1:" + port() + "/a", writer));
  wait_until_connected(*writer, collector);
  listener.reset();
  const auto count = collector.chunks().size();
  for (uint32_t sequence = 1; sequence <= 5; ++sequence) {
    ASSERT_FALSE(writer->write(make_chunk(STREAM, sequence)));
  }
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(collector.chunks().size(), count);
}

TEST_F(WebSocketTransportTest, BadEndpointsAreRefused)
{
  auto websocket = transport();
  ASSERT_TRUE(websocket);
  std::unique_ptr<ChunkWriter> writer;
  EXPECT_TRUE(websocket->open_writer("capture_audio_chunks", writer));
  EXPECT_FALSE(writer);
  std::unique_ptr<ChunkListener> listener;
  EXPECT_TRUE(websocket->listen("serve://host_without_port/x", [](ChunkEvent) {}, listener));
  EXPECT_FALSE(listener);
}

TEST_F(WebSocketTransportTest, BadEncodingFailsInitialization)
{
  node_ = std::make_shared<rclcpp::Node>("websocket_transport_test",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("websocket.encoding",
        "flac")}));
  registry_ = std::make_unique<AudioTransportRegistry>(*node_);
  std::string error;
  EXPECT_EQ(registry_->get("websocket", error), nullptr);
  EXPECT_NE(error.find("websocket.encoding"), std::string::npos) << error;
}
