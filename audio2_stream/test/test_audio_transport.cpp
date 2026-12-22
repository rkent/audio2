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

// Tests of audio transports: AudioTransportRegistry, the built-in memory transport, and
// ChunkSink, which sends a stream through a transport

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <sndfile.hh>
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/AudioTransportRegistry.hpp"
#include "audio2_stream/ChunkInput.hpp"
#include "audio2_stream/ChunkSink.hpp"
#include "rclcpp/rclcpp.hpp"

using audio2_stream::AudioTransport;
using audio2_stream::AudioTransportRegistry;
using audio2_stream::ChunkCallback;
using audio2_stream::ChunkEvent;
using audio2_stream::ChunkInput;
using audio2_stream::ChunkListener;
using audio2_stream::ChunkSink;
using audio2_stream::ChunkWriter;
using namespace std::chrono_literals;

namespace
{

// Chunks a listener received, to wait for from the test's thread
class Received
{
public:
  ChunkCallback callback()
  {
    return [this](ChunkEvent chunk) {
             std::lock_guard<std::mutex> lock(mutex_);
             chunks_.push_back(std::move(chunk));
             changed_.notify_all();
           };
  }

  // Wait until a chunk that ends a stream has arrived
  bool wait_for_end(std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, timeout, [this] {
               return std::any_of(chunks_.begin(), chunks_.end(),
                      [](const ChunkEvent & c) {return c.end;});
             });
  }

  std::vector<ChunkEvent> chunks()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return chunks_;
  }

private:
  std::mutex mutex_;
  std::condition_variable changed_;
  std::vector<ChunkEvent> chunks_;
};

ChunkEvent audio_chunk(uint8_t stream, uint32_t sequence, float value)
{
  ChunkEvent chunk;
  chunk.stream_id[0] = stream;
  chunk.sequence = sequence;
  chunk.audio.samplerate = 16000;
  chunk.audio.channels = 1;
  chunk.audio.samples.assign(160, value);
  return chunk;
}

// A transport whose initialize() fails until told otherwise, counting its calls
class FlakyTransport : public AudioTransport
{
public:
  std::optional<std::string> initialize(rclcpp::Node &, const std::string & name) override
  {
    ++initialized;
    name_seen = name;
    if (fail) {
      return std::string("not yet");
    }
    return std::nullopt;
  }
  std::optional<std::string> open_writer(
    const std::string &, std::unique_ptr<ChunkWriter> &) override
  {
    return std::string("unused");
  }
  std::optional<std::string> listen(
    const std::string &, ChunkCallback, std::unique_ptr<ChunkListener> &) override
  {
    return std::string("unused");
  }

  bool fail = true;
  int initialized = 0;
  std::string name_seen;
};

// A writer that fails at one chunk, recording what it was given
class FailingWriter : public ChunkWriter
{
public:
  explicit FailingWriter(uint32_t fail_at)
  : fail_at_(fail_at) {}

  std::optional<std::string> write(const ChunkEvent & chunk) override
  {
    std::lock_guard<std::mutex> lock(*mutex);
    written->push_back(chunk);
    if (!chunk.end && chunk.sequence == fail_at_) {
      return std::string("the line is down");
    }
    return std::nullopt;
  }

  std::shared_ptr<std::mutex> mutex = std::make_shared<std::mutex>();
  std::shared_ptr<std::vector<ChunkEvent>> written = std::make_shared<std::vector<ChunkEvent>>();

private:
  uint32_t fail_at_;
};

// A temporary file, removed when this is destroyed: after anything that has it open, if
// declared before it, since Windows cannot remove a file that is open
struct TempFile
{
  std::string path;
  ~TempFile()
  {
    std::error_code error;
    std::filesystem::remove(path, error);
  }
};

// A mono float WAV file of frames frames at samplerate, with a different value at each frame
TempFile write_test_file(const std::string & name, int samplerate, int frames)
{
  const std::string path = (std::filesystem::temp_directory_path() / name).string();
  std::vector<float> samples;
  samples.reserve(static_cast<std::size_t>(frames));
  for (int i = 0; i < frames; ++i) {
    samples.push_back(0.5f * static_cast<float>(std::sin(0.01 * i)));
  }
  SndfileHandle file(path, SFM_WRITE, SF_FORMAT_WAV | SF_FORMAT_FLOAT, 1, samplerate);
  EXPECT_FALSE(file.error()) << file.strError();
  file.writef(samples.data(), frames);
  return TempFile{path};
}

}  // namespace

class AudioTransportTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("audio_transport_test");
  }

  // The memory transport, through pluginlib
  std::shared_ptr<AudioTransport> memory()
  {
    if (!registry_) {
      registry_ = std::make_unique<AudioTransportRegistry>(*node_);
    }
    std::string error;
    auto transport = registry_->get(AudioTransportRegistry::MEMORY_TRANSPORT, error);
    EXPECT_NE(transport, nullptr) << error;
    return transport;
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<AudioTransportRegistry> registry_;
};

TEST_F(AudioTransportTest, PluginlibFindsMemoryTransport)
{
  AudioTransportRegistry registry(*node_);
  auto names = registry.names();
  EXPECT_NE(std::find(names.begin(), names.end(), "memory"), names.end())
    << "the memory transport plugin should be installed";
  std::string error;
  auto first = registry.get("memory", error);
  ASSERT_NE(first, nullptr) << error;
  EXPECT_EQ(registry.get("memory", error), first) << "one instance, initialized once";
  EXPECT_EQ(registry.get("no-such-transport", error), nullptr);
  EXPECT_NE(error.find("not installed"), std::string::npos) << error;
}

TEST_F(AudioTransportTest, FailedInitializeIsRetried)
{
  auto flaky = std::make_shared<FlakyTransport>();
  AudioTransportRegistry registry(*node_, {{"flaky", flaky}, {"bad name!", flaky}});
  EXPECT_EQ(registry.names(), std::vector<std::string>{"flaky"});
  std::string error;
  EXPECT_EQ(registry.get("flaky", error), nullptr);
  EXPECT_NE(error.find("not yet"), std::string::npos) << error;
  flaky->fail = false;
  EXPECT_EQ(registry.get("flaky", error), flaky);
  EXPECT_EQ(registry.get("flaky", error), flaky);
  EXPECT_EQ(flaky->initialized, 2);
  EXPECT_EQ(flaky->name_seen, "flaky");
}

TEST_F(AudioTransportTest, MemoryDeliversToListenersOfTheEndpoint)
{
  auto transport = memory();
  ASSERT_NE(transport, nullptr);
  Received a1;
  Received a2;
  Received b;
  std::unique_ptr<ChunkListener> la1;
  std::unique_ptr<ChunkListener> la2;
  std::unique_ptr<ChunkListener> lb;
  ASSERT_FALSE(transport->listen("memory_test_a", a1.callback(), la1));
  ASSERT_FALSE(transport->listen("memory_test_a", a2.callback(), la2));
  ASSERT_FALSE(transport->listen("memory_test_b", b.callback(), lb));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(transport->open_writer("memory_test_a", writer));

  ASSERT_FALSE(writer->write(audio_chunk(7, 1, 0.25f)));
  ChunkEvent end;
  end.stream_id[0] = 7;
  end.end = true;
  ASSERT_FALSE(writer->write(end));

  for (auto * received : {&a1, &a2}) {
    auto chunks = received->chunks();
    ASSERT_EQ(chunks.size(), 2u);
    EXPECT_EQ(chunks[0].stream_id[0], 7);
    EXPECT_EQ(chunks[0].sequence, 1u);
    EXPECT_EQ(chunks[0].audio.samples, std::vector<float>(160, 0.25f));
    EXPECT_TRUE(chunks[1].end);
  }
  EXPECT_TRUE(b.chunks().empty());
}

TEST_F(AudioTransportTest, MemoryStopsAtListenerDestruction)
{
  auto transport = memory();
  ASSERT_NE(transport, nullptr);
  Received received;
  std::unique_ptr<ChunkListener> listener;
  ASSERT_FALSE(transport->listen("memory_test_stop", received.callback(), listener));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(transport->open_writer("memory_test_stop", writer));
  writer->write(audio_chunk(1, 1, 0.0f));
  listener.reset();
  writer->write(audio_chunk(1, 2, 0.0f));
  EXPECT_EQ(received.chunks().size(), 1u);
}

// A callback may itself write, as a node that relays audio would
TEST_F(AudioTransportTest, MemoryCallbackMayWrite)
{
  auto transport = memory();
  ASSERT_NE(transport, nullptr);
  std::unique_ptr<ChunkWriter> relay;
  ASSERT_FALSE(transport->open_writer("memory_test_relayed", relay));
  std::unique_ptr<ChunkListener> first;
  ASSERT_FALSE(transport->listen("memory_test_relay", [&relay](ChunkEvent chunk) {
      relay->write(chunk);
    }, first));
  Received received;
  std::unique_ptr<ChunkListener> second;
  ASSERT_FALSE(transport->listen("memory_test_relayed", received.callback(), second));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(transport->open_writer("memory_test_relay", writer));
  writer->write(audio_chunk(2, 1, 0.5f));
  ASSERT_EQ(received.chunks().size(), 1u);
  EXPECT_EQ(received.chunks()[0].stream_id[0], 2);
}

TEST_F(AudioTransportTest, MemoryRefusesEmptyEndpoint)
{
  auto transport = memory();
  ASSERT_NE(transport, nullptr);
  std::unique_ptr<ChunkWriter> writer;
  EXPECT_TRUE(transport->open_writer("", writer).has_value());
  EXPECT_EQ(writer, nullptr);
  std::unique_ptr<ChunkListener> listener;
  EXPECT_TRUE(transport->listen("", [](ChunkEvent) {}, listener).has_value());
  EXPECT_EQ(listener, nullptr);
}

// A file streamed through a ChunkSink arrives whole, in order, with the stream's id and options,
// and then its end
TEST_F(AudioTransportTest, ChunkSinkSendsTheWholeStream)
{
  constexpr int FRAMES = 4800;  // 0.1 s
  const TempFile file = write_test_file("chunk_sink_test.wav", 48000, FRAMES);
  const std::string & path = file.path;
  auto transport = memory();
  ASSERT_NE(transport, nullptr);
  Received received;
  std::unique_ptr<ChunkListener> listener;
  ASSERT_FALSE(transport->listen("chunk_sink_test", received.callback(), listener));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(transport->open_writer("chunk_sink_test", writer));

  ChunkSink::Options options;
  options.description = "sink test";
  options.handle = audio2_stream_msgs::msg::StreamHeader::HANDLE_QUEUE;
  options.frame_id = "mic_link";
  options.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  auto source = std::make_unique<SndFileSource>(path);
  ASSERT_FALSE(source->open().has_value());
  AudioStream stream(std::move(source),
    std::make_unique<ChunkSink>(transport, std::move(writer), options), "chunk sink test", 480);
  ASSERT_FALSE(stream.start().has_value());
  ASSERT_TRUE(received.wait_for_end(5s));
  stream.shutdown();
  EXPECT_FALSE(stream.error().has_value()) << *stream.error();

  auto chunks = received.chunks();
  ASSERT_GE(chunks.size(), 2u);
  EXPECT_TRUE(chunks.back().end);
  std::vector<float> samples;
  for (std::size_t i = 0; i < chunks.size(); ++i) {
    const auto & chunk = chunks[i];
    EXPECT_EQ(chunk.stream_id, stream.uuid().uuid);
    EXPECT_EQ(chunk.description, "sink test");
    EXPECT_EQ(chunk.handle, audio2_stream_msgs::msg::StreamHeader::HANDLE_QUEUE);
    EXPECT_EQ(chunk.frame_id, "mic_link");
    EXPECT_EQ(chunk.stamp.get_clock_type(), RCL_STEADY_TIME);
    if (chunk.end) {
      EXPECT_EQ(i, chunks.size() - 1) << "only the last chunk ends the stream";
      continue;
    }
    EXPECT_EQ(chunk.sequence, i + 1);
    EXPECT_EQ(chunk.audio.samplerate, 48000);
    EXPECT_EQ(chunk.audio.channels, 1);
    samples.insert(samples.end(), chunk.audio.samples.begin(), chunk.audio.samples.end());
  }
  ASSERT_EQ(samples.size(), static_cast<std::size_t>(FRAMES));
  for (std::size_t i = 0; i < samples.size(); ++i) {
    EXPECT_FLOAT_EQ(samples[i], 0.5f * static_cast<float>(std::sin(0.01 * static_cast<double>(i))))
      << "frame " << i;
  }
}

// A writer's error ends the stream with that error, and the end is still sent
TEST_F(AudioTransportTest, ChunkSinkReportsWriteErrors)
{
  const TempFile file = write_test_file("chunk_sink_error_test.wav", 48000, 4800);
  const std::string & path = file.path;
  auto writer = std::make_unique<FailingWriter>(2);
  auto mutex = writer->mutex;
  auto written = writer->written;
  ChunkSink::Options options;
  options.description = "failing";
  auto source = std::make_unique<SndFileSource>(path);
  ASSERT_FALSE(source->open().has_value());
  AudioStream stream(std::move(source),
    std::make_unique<ChunkSink>(nullptr, std::move(writer), options),
    "chunk sink error test", 480);
  ASSERT_FALSE(stream.start().has_value());
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!stream.sink_done() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(stream.sink_done());
  stream.shutdown();

  ASSERT_TRUE(stream.error().has_value());
  EXPECT_NE(stream.error()->find("the line is down"), std::string::npos) << *stream.error();
  std::lock_guard<std::mutex> lock(*mutex);
  ASSERT_EQ(written->size(), 3u) << "chunks 1 and 2, then the end";
  EXPECT_EQ((*written)[1].sequence, 2u);
  EXPECT_TRUE((*written)[2].end);
}

// The ros transport carries chunks as AudioChunk messages, encoded as the node's chunk_encoding
// parameter says, and calls back from the node's executor
TEST_F(AudioTransportTest, RosCarriesChunksAsMessages)
{
  auto node = std::make_shared<rclcpp::Node>("ros_transport_test",
      rclcpp::NodeOptions().parameter_overrides({{"chunk_encoding", "f32le"}}));
  AudioTransportRegistry registry(*node);
  std::string error;
  auto transport = registry.get(AudioTransportRegistry::ROS_TRANSPORT, error);
  ASSERT_NE(transport, nullptr) << error;
  EXPECT_TRUE(transport->calls_from_executor());
  EXPECT_TRUE(node->has_parameter("chunk_qos_depth")) << "declared for the topics' QoS";

  std::vector<ChunkEvent> received;
  std::unique_ptr<ChunkInput> input;
  ASSERT_FALSE(ChunkInput::open(*node, transport, "ros_transport_test_chunks",
    [&received](ChunkEvent chunk) {received.push_back(std::move(chunk));}, input));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(transport->open_writer("ros_transport_test_chunks", writer));
  EXPECT_EQ(node->get_parameter("chunk_encoding").as_string(), "f32le");

  ChunkEvent chunk = audio_chunk(3, 1, 0.0f);
  for (std::size_t i = 0; i < chunk.audio.samples.size(); ++i) {
    chunk.audio.samples[i] = 0.001f * static_cast<float>(i);
  }
  chunk.handle = audio2_stream_msgs::msg::StreamHeader::HANDLE_QUEUE;
  chunk.description = "ros test";
  chunk.frame_id = "mic_link";
  chunk.stamp = rclcpp::Time(5, 0, RCL_ROS_TIME);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  // Until the subscription matches, a message may be lost: send until one arrives
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (received.empty() && std::chrono::steady_clock::now() < deadline) {
    ASSERT_FALSE(writer->write(chunk));
    executor.spin_some(50ms);
  }
  ASSERT_FALSE(received.empty());
  ChunkEvent end;
  end.stream_id = chunk.stream_id;
  end.end = true;
  ASSERT_FALSE(writer->write(end));
  while (!received.back().end && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(50ms);
  }
  ASSERT_TRUE(received.back().end);

  const ChunkEvent & first = received.front();
  EXPECT_EQ(first.stream_id, chunk.stream_id);
  EXPECT_EQ(first.sequence, 1u);
  EXPECT_EQ(first.handle, audio2_stream_msgs::msg::StreamHeader::HANDLE_QUEUE);
  EXPECT_EQ(first.description, "ros test");
  EXPECT_EQ(first.frame_id, "mic_link");
  EXPECT_EQ(first.stamp.nanoseconds(), 5'000'000'000);
  EXPECT_EQ(first.audio.samplerate, 16000);
  EXPECT_EQ(first.audio.channels, 1);
  EXPECT_EQ(first.audio.samples, chunk.audio.samples) << "f32le carries the samples exactly";
  EXPECT_EQ(received.back().stream_id, chunk.stream_id);
}

// For a transport that calls back from its own threads, ChunkInput hands each chunk to the
// node's executor
TEST_F(AudioTransportTest, ChunkInputHandsChunksToTheExecutor)
{
  auto transport = memory();
  ASSERT_NE(transport, nullptr);
  ASSERT_FALSE(transport->calls_from_executor());
  std::vector<uint32_t> sequences;
  std::vector<std::thread::id> threads;
  std::unique_ptr<ChunkInput> input;
  ASSERT_FALSE(ChunkInput::open(*node_, transport, "chunk_input_test",
    [&](ChunkEvent chunk) {
      sequences.push_back(chunk.sequence);
      threads.push_back(std::this_thread::get_id());
    }, input));
  std::unique_ptr<ChunkWriter> writer;
  ASSERT_FALSE(transport->open_writer("chunk_input_test", writer));

  std::thread sender([&writer] {
      for (uint32_t sequence = 1; sequence <= 3; ++sequence) {
        writer->write(audio_chunk(4, sequence, 0.0f));
      }
    });
  sender.join();
  EXPECT_TRUE(sequences.empty()) << "nothing is delivered until the executor runs";

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (sequences.size() < 3 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(20ms);
  }
  EXPECT_EQ(sequences, (std::vector<uint32_t>{1, 2, 3}));
  for (const auto & id : threads) {
    EXPECT_EQ(id, std::this_thread::get_id()) << "delivered on the executor's thread";
  }

  // Once the input is destroyed, nothing more arrives
  input.reset();
  writer->write(audio_chunk(4, 4, 0.0f));
  executor.spin_some(20ms);
  EXPECT_EQ(sequences.size(), 3u);
}
