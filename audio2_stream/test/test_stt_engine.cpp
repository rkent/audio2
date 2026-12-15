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

// Tests of SttEngineRegistry, SttStream with engines, and the level engine plugin

#include <gtest/gtest.h>
#include <sndfile.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio2_stream/ChunkRecorder.hpp"
#include "audio2_stream/config.hpp"
#include "audio2_stream/SttEngine.hpp"
#include "audio2_stream/SttEngineRegistry.hpp"
#include "audio2_stream/SttStream.hpp"

using audio2_stream::SttEngine;
using audio2_stream::SttEngineRegistry;
using audio2_stream::SttEngineSlot;
using audio2_stream::SttInputFormat;
using audio2_stream::SttParams;
using audio2_stream::SttSession;
using audio2_stream::SttStream;
using audio2_stream::SttTranscript;
using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
using namespace std::chrono_literals;

// Chunks in raw float samples, which decode to exactly the samples encoded
const audio2_stream::ChunkEncoding F32_CHUNKS{
  audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_F32LE, 0};

namespace
{

// An engine whose behaviour each test sets, and which records how it was used
class FakeEngine : public SttEngine
{
public:
  // Behaviour
  std::optional<std::string> init_error;
  SttInputFormat format{16000, 1};
  bool safe = false;
  // feed() waits for stop
  bool block_until_stop = false;
  // feed() waits while this is set, having set held
  std::atomic<bool> hold{false};
  std::atomic<bool> held{false};
  // finish() reports one result with these offsets
  double result_start = 1.0;
  double result_end = 2.0;

  // Records, guarded by mutex
  std::mutex mutex;
  std::size_t frames_fed = 0;
  // Frames of each feed()
  std::vector<std::size_t> feeds;
  std::vector<float> samples;
  int sessions = 0;
  int finishes = 0;
  SttParams last_params;
  std::atomic<int> running{0};
  std::atomic<int> max_running{0};

  std::optional<std::string> initialize(rclcpp::Node &, const std::string &) override
  {
    return init_error;
  }

  SttInputFormat input_format() const override {return format;}

  std::unique_ptr<SttSession> start(
    const SttParams & params, const ResultCallback & on_result, const std::atomic<bool> & stop,
    std::string &) override
  {
    std::lock_guard<std::mutex> lock(mutex);
    sessions++;
    last_params = params;
    return std::make_unique<Session>(*this, on_result, stop);
  }

  bool thread_safe() const override {return safe;}

  std::size_t fed()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return frames_fed;
  }

private:
  class Session : public SttSession
  {
public:
    Session(FakeEngine & engine, ResultCallback on_result, const std::atomic<bool> & stop)
    : engine_(engine), on_result_(std::move(on_result)), stop_(stop)
    {
      int now = ++engine_.running;
      int max = engine_.max_running.load();
      while (now > max && !engine_.max_running.compare_exchange_weak(max, now)) {
      }
    }

    ~Session() override {engine_.running--;}

    std::optional<std::string> feed(const float * samples, std::size_t frames) override
    {
      while (engine_.block_until_stop && !stop_.load()) {
        std::this_thread::sleep_for(1ms);
      }
      while (engine_.hold.load() && !stop_.load()) {
        engine_.held = true;
        std::this_thread::sleep_for(1ms);
      }
      std::this_thread::sleep_for(1ms);  // So concurrent sessions overlap
      std::lock_guard<std::mutex> lock(engine_.mutex);
      engine_.frames_fed += frames;
      engine_.feeds.push_back(frames);
      engine_.samples.insert(engine_.samples.end(), samples,
        samples + frames * engine_.format.channels);
      return std::nullopt;
    }

    std::optional<std::string> finish() override
    {
      {
        std::lock_guard<std::mutex> lock(engine_.mutex);
        engine_.finishes++;
      }
      SttTranscript transcript;
      transcript.text = "hello";
      transcript.start_seconds = engine_.result_start;
      transcript.end_seconds = engine_.result_end;
      on_result_(transcript);
      return std::nullopt;
    }

private:
    FakeEngine & engine_;
    ResultCallback on_result_;
    const std::atomic<bool> & stop_;
  };
};

// A result as the stream delivers it
struct Delivered
{
  SttTranscript transcript;
  rclcpp::Time start;
  rclcpp::Time end;
};

class SttEngineTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("stt_engine_test");
  }

  // A registry with one FakeEngine, as provider "fake"; engine_ points to the engine
  std::unique_ptr<SttEngineRegistry> make_registry()
  {
    auto engine = new FakeEngine();
    engine_ = engine;
    std::map<std::string, SttEngineSlot::EnginePtr> engines;
    engines["fake"] = SttEngineSlot::EnginePtr(engine, [](SttEngine * e) {delete e;});
    return std::make_unique<SttEngineRegistry>(*node_, std::move(engines));
  }

  std::unique_ptr<SttStream> make_stream(std::shared_ptr<SttEngineSlot> slot)
  {
    SttParams params;
    params.model = "a-model";
    params.description = "test stream";
    return std::make_unique<SttStream>(std::move(slot), params,
             [this](const SttTranscript & transcript, const rclcpp::Time & start,
             const rclcpp::Time & end) {
               std::lock_guard<std::mutex> lock(results_mutex_);
               results_.push_back({transcript, start, end});
        }, SttStream::Options{});
  }

  // A chunk of frames frames of a 440 Hz sine, starting at frame offset, at amplitude
  static AudioChunk make_chunk(
    uint32_t sequence, int samplerate, int channels, std::size_t frames, std::size_t offset = 0,
    float amplitude = 0.5f)
  {
    std::vector<float> samples(frames * channels);
    for (std::size_t f = 0; f < frames; ++f) {
      const float value = amplitude *
        static_cast<float>(std::sin(2 * M_PI * 440.0 * (offset + f) / samplerate));
      for (int c = 0; c < channels; ++c) {
        samples[f * channels + c] = value;
      }
    }
    AudioChunk chunk;
    chunk.header.sequence = sequence;
    chunk.header.description = "test stream";
    chunk.header.chunk_start_time.sec = 100;
    chunk.header.chunk_start_time.nanosec = 0;
    auto err = audio2_stream::encode_chunk_audio(samples.data(), frames, channels, samplerate,
        F32_CHUNKS, chunk);
    EXPECT_FALSE(err.has_value()) << *err;
    return chunk;
  }

  static AudioChunk eos_chunk()
  {
    AudioChunk chunk;
    chunk.header.sequence = chunk.header.SEQUENCE_EOS;
    return chunk;
  }

  std::vector<Delivered> results()
  {
    std::lock_guard<std::mutex> lock(results_mutex_);
    return results_;
  }

  rclcpp::Node::SharedPtr node_;
  FakeEngine * engine_ = nullptr;
  std::mutex results_mutex_;
  std::vector<Delivered> results_;
};

}  // namespace

TEST_F(SttEngineTest, DefaultProvider)
{
  auto make_engines = [](const std::vector<std::string> & names) {
      std::map<std::string, SttEngineSlot::EnginePtr> engines;
      for (const auto & name : names) {
        engines[name] = SttEngineSlot::EnginePtr(new FakeEngine(), [](SttEngine * e) {delete e;});
      }
      return engines;
    };
  // The node does not declare stt_default_provider, so whisper is wanted
  SttEngineRegistry with_whisper(*node_, make_engines({"level", "whisper", "other"}));
  EXPECT_EQ(with_whisper.default_provider(), "whisper");
  EXPECT_EQ(with_whisper.find(""), with_whisper.find("whisper"));

  SttEngineRegistry without(*node_, make_engines({"level", "zeta", "alpha"}));
  EXPECT_EQ(without.default_provider(), "alpha") << "the first, other than level";

  SttEngineRegistry level_only(*node_, make_engines({"level"}));
  EXPECT_EQ(level_only.default_provider(), "") << "level is never a fallback";
  EXPECT_EQ(level_only.find(""), nullptr);

  auto node = std::make_shared<rclcpp::Node>("stt_default_test", rclcpp::NodeOptions()
      .parameter_overrides({{SttEngineRegistry::DEFAULT_PROVIDER_PARAMETER, "level"}})
      .automatically_declare_parameters_from_overrides(true));
  SttEngineRegistry chosen(*node, make_engines({"level", "whisper"}));
  EXPECT_EQ(chosen.default_provider(), "level") << "but may be chosen";

  SttEngineRegistry invalid(*node_, make_engines({"bad/name", "ok"}));
  EXPECT_EQ(invalid.names(), (std::vector<std::string>{"ok"}));
}

TEST_F(SttEngineTest, ConvertsAndFinishes)
{
  auto registry = make_registry();
  auto stream = make_stream(registry->find("fake"));
  const std::size_t chunk_frames = 480;  // 10 ms at 48000 Hz
  const int chunks = 100;                // 1 s
  for (int i = 0; i < chunks; ++i) {
    auto problem = stream->feed(make_chunk(i + 1, 48000, 2, chunk_frames, i * chunk_frames),
        std::chrono::steady_clock::now());
    EXPECT_FALSE(problem.has_value()) << *problem;
  }
  stream->feed(eos_chunk(), std::chrono::steady_clock::now());
  ASSERT_TRUE(stream->wait_done(10s));
  EXPECT_FALSE(stream->error().has_value());

  // One second, resampled to 16000 Hz mono; the resampler's delay is flushed at the end
  const auto fed = engine_->fed();
  EXPECT_NEAR(static_cast<double>(fed), 16000.0, 100.0);
  EXPECT_EQ(engine_->finishes, 1);
  EXPECT_EQ(engine_->last_params.model, "a-model");
  // Stereo of the same signal, averaged to mono: the sine's amplitude survives
  float peak = 0.0f;
  for (float sample : engine_->samples) {
    peak = std::max(peak, std::abs(sample));
  }
  EXPECT_NEAR(peak, 0.5f, 0.05f);

  auto delivered = results();
  ASSERT_EQ(delivered.size(), 1u);
  EXPECT_EQ(delivered[0].transcript.text, "hello");
  EXPECT_EQ(delivered[0].start,
      rclcpp::Time(101, 0, RCL_ROS_TIME)) << "first chunk at 100 s, plus 1 s";
  EXPECT_EQ(delivered[0].end, rclcpp::Time(102, 0, RCL_ROS_TIME));
}

TEST_F(SttEngineTest, KeepsFormatWithoutResampling)
{
  auto registry = make_registry();
  engine_->format = {16000, 2};
  auto stream = make_stream(registry->find("fake"));
  stream->feed(make_chunk(1, 16000, 1, 1600), std::chrono::steady_clock::now());
  stream->finish();
  ASSERT_TRUE(stream->wait_done(10s));
  EXPECT_EQ(engine_->fed(), 1600u) << "the same rate: frames pass through";
  ASSERT_EQ(engine_->samples.size(), 3200u) << "mono copied to both channels";
  EXPECT_EQ(engine_->samples[200], engine_->samples[201]);
}

TEST_F(SttEngineTest, FillsLostChunksWithSilence)
{
  auto registry = make_registry();
  auto stream = make_stream(registry->find("fake"));
  const auto now = std::chrono::steady_clock::now();
  EXPECT_FALSE(stream->feed(make_chunk(1, 16000, 1, 160), now).has_value());
  EXPECT_FALSE(stream->feed(make_chunk(2, 16000, 1, 160), now).has_value());
  auto problem = stream->feed(make_chunk(5, 16000, 1, 160), now);
  ASSERT_TRUE(problem.has_value());
  EXPECT_NE(problem->find("2 chunks"), std::string::npos) << *problem;
  EXPECT_TRUE(stream->feed(make_chunk(5, 16000, 1, 160), now).has_value()) << "a repeat";
  stream->finish();
  ASSERT_TRUE(stream->wait_done(10s));
  EXPECT_EQ(engine_->fed(), 5u * 160u) << "3 chunks, and 2 of silence";
}

TEST_F(SttEngineTest, InitializationFailureEndsStream)
{
  auto registry = make_registry();
  engine_->init_error = "model missing";
  auto stream = make_stream(registry->find("fake"));
  stream->feed(make_chunk(1, 16000, 1, 160), std::chrono::steady_clock::now());
  ASSERT_TRUE(stream->wait_done(10s));
  ASSERT_TRUE(stream->error().has_value());
  EXPECT_EQ(*stream->error(), "model missing");
  EXPECT_EQ(engine_->sessions, 0);
  EXPECT_TRUE(results().empty());
}

TEST_F(SttEngineTest, SessionsOfUnsafeEngineAreSerialized)
{
  auto registry = make_registry();
  auto slot = registry->find("fake");
  std::vector<std::unique_ptr<SttStream>> streams;
  streams.reserve(3);
  for (int i = 0; i < 3; ++i) {
    streams.push_back(make_stream(slot));
  }
  for (uint32_t seq = 1; seq <= 20; ++seq) {
    for (auto & stream : streams) {
      stream->feed(make_chunk(seq, 16000, 1, 160), std::chrono::steady_clock::now());
    }
  }
  for (auto & stream : streams) {
    stream->finish();
  }
  for (auto & stream : streams) {
    ASSERT_TRUE(stream->wait_done(10s));
  }
  EXPECT_EQ(engine_->max_running.load(), 1);
  EXPECT_EQ(engine_->sessions, 3);
  EXPECT_EQ(results().size(), 3u);
}

TEST_F(SttEngineTest, SessionsOfSafeEngineOverlap)
{
  auto registry = make_registry();
  engine_->safe = true;
  engine_->block_until_stop = true;
  auto slot = registry->find("fake");
  auto first = make_stream(slot);
  auto second = make_stream(slot);
  first->feed(make_chunk(1, 16000, 1, 160), std::chrono::steady_clock::now());
  second->feed(make_chunk(1, 16000, 1, 160), std::chrono::steady_clock::now());
  for (int i = 0; i < 1000 && engine_->max_running.load() < 2; ++i) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(engine_->max_running.load(), 2);
  // Destroying the streams stops their blocked sessions
}

// While the engine is busy, as with a slow transcription, chunks wait; it is then given them
// all at once, so that it sees the speech it has missed in one piece
TEST_F(SttEngineTest, FeedsAudioWaitingAllAtOnce)
{
  auto registry = make_registry();
  engine_->hold = true;
  auto stream = make_stream(registry->find("fake"));
  const auto now = std::chrono::steady_clock::now();
  stream->feed(make_chunk(1, 16000, 1, 160), now);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!engine_->held && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(engine_->held) << "the first chunk reached the engine";
  for (uint32_t seq = 2; seq <= 10; ++seq) {
    stream->feed(make_chunk(seq, 16000, 1, 160, (seq - 1) * 160), now);
  }
  engine_->hold = false;
  stream->feed(eos_chunk(), now);
  ASSERT_TRUE(stream->wait_done(5s));
  EXPECT_FALSE(stream->error().has_value());
  std::lock_guard<std::mutex> lock(engine_->mutex);
  EXPECT_EQ(engine_->feeds, (std::vector<std::size_t>{160, 9 * 160}));
}

TEST_F(SttEngineTest, StopAbandonsSession)
{
  auto registry = make_registry();
  engine_->block_until_stop = true;
  auto stream = make_stream(registry->find("fake"));
  stream->feed(make_chunk(1, 16000, 1, 160), std::chrono::steady_clock::now());
  stream->finish();
  EXPECT_FALSE(stream->wait_done(100ms));
  stream->stop();
  ASSERT_TRUE(stream->wait_done(5s));
  EXPECT_FALSE(stream->error().has_value());
  EXPECT_EQ(engine_->finishes, 0) << "abandoned, not finished";
  EXPECT_TRUE(results().empty());
}

TEST_F(SttEngineTest, FinishWithoutAudio)
{
  auto registry = make_registry();
  auto stream = make_stream(registry->find("fake"));
  stream->finish();
  EXPECT_TRUE(stream->wait_done(1s));
  EXPECT_EQ(engine_->sessions, 0);
}

// The installed "level" plugin, through pluginlib: two bursts of tone, with silence between
TEST_F(SttEngineTest, PluginlibFindsLevelEngine)
{
  SttEngineRegistry registry(*node_);
  auto slot = registry.find("level");
  ASSERT_NE(slot, nullptr) << "the level engine plugin should be installed";
  auto stream = make_stream(slot);
  const std::size_t chunk_frames = 441;  // 10 ms at 44100 Hz
  uint32_t seq = 0;
  auto feed = [&](int chunks, float amplitude) {
      for (int i = 0; i < chunks; ++i) {
        ++seq;
        stream->feed(make_chunk(seq, 44100, 1, chunk_frames, seq * chunk_frames, amplitude),
          std::chrono::steady_clock::now());
      }
    };
  feed(50, 0.0f);   // 0.5 s of silence
  feed(100, 0.3f);  // 1 s of tone
  feed(50, 0.0f);
  feed(50, 0.3f);   // 0.5 s of tone, ending the stream
  stream->finish();
  ASSERT_TRUE(stream->wait_done(10s));
  ASSERT_FALSE(stream->error().has_value()) << *stream->error();

  auto delivered = results();
  ASSERT_EQ(delivered.size(), 2u);
  auto length = [](const SttTranscript & t) {return t.end_seconds - t.start_seconds;};
  EXPECT_EQ(delivered[0].transcript.text.rfind("[sound ", 0), 0u) << delivered[0].transcript.text;
  EXPECT_NEAR(delivered[0].transcript.start_seconds, 0.5, 0.03);
  EXPECT_NEAR(length(delivered[0].transcript), 1.0, 0.03);
  EXPECT_NEAR(delivered[1].transcript.start_seconds, 2.0, 0.03);
  EXPECT_NEAR(length(delivered[1].transcript), 0.5, 0.03);
  EXPECT_TRUE(delivered[1].transcript.is_final);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
