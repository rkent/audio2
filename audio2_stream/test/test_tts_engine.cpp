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

// Tests of TtsEngineRegistry, TtsEngineSlot, and TtsSource with engines

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/TtsEngine.hpp"
#include "audio2_stream/TtsEngineRegistry.hpp"
#include "stream_test_access.hpp"

using audio2_stream::TtsAudioFormat;
using audio2_stream::TtsEngine;
using audio2_stream::TtsEngineRegistry;
using audio2_stream::TtsEngineSlot;
using audio2_stream::TtsParams;
using audio2_stream::TtsSampleFormat;
using namespace std::chrono_literals;

namespace
{

// An engine whose behaviour each test sets, and which records how it was used
class FakeEngine : public TtsEngine
{
public:
  // Behaviour
  std::optional<std::string> init_error;
  bool init_throws = false;
  // initialize() waits until this is set
  std::atomic<bool> init_release{true};
  bool safe = false;
  bool send_format = true;
  TtsAudioFormat format{16000, 1, TtsSampleFormat::S16};
  std::size_t frames = 1000;
  std::size_t piece_frames = 100;
  // synthesize() waits for stop before sending any audio
  bool block_until_stop = false;
  // synthesize() sleeps this long first, so concurrent calls overlap
  std::chrono::milliseconds delay{0};

  // Records
  std::atomic<int> init_calls{0};
  std::atomic<int> synth_calls{0};
  std::atomic<int> running{0};
  std::atomic<int> max_running{0};
  std::atomic<bool> format_accepted{true};
  std::atomic<bool> audio_accepted{true};
  std::atomic<int> wakes{0};

  std::optional<std::string> initialize(rclcpp::Node &, const std::string &) override
  {
    init_calls++;
    init_release.wait(false);
    if (init_throws) {
      throw std::runtime_error("model file missing");
    }
    return init_error;
  }

  std::optional<std::string> synthesize(
    const TtsParams &, const FormatCallback & on_format, const AudioCallback & on_audio,
    const std::atomic<bool> & stop) override
  {
    synth_calls++;
    int now_running = ++running;
    int max = max_running.load();
    while (now_running > max && !max_running.compare_exchange_weak(max, now_running)) {
    }
    std::this_thread::sleep_for(delay);
    auto result = run(on_format, on_audio, stop);
    running--;
    return result;
  }

  bool thread_safe() const override {return safe;}

  void wake() override
  {
    wakes++;
    wakes.notify_all();
  }

private:
  std::optional<std::string> run(
    const FormatCallback & on_format, const AudioCallback & on_audio,
    const std::atomic<bool> & stop)
  {
    if (send_format && !on_format(format)) {
      format_accepted = false;
      return std::string("format refused");
    }
    while (block_until_stop) {
      int seen = wakes.load();
      if (stop.load()) {
        return std::string("stopped");
      }
      wakes.wait(seen);
    }
    std::vector<int16_t> piece(piece_frames * format.channels, 1000);
    for (std::size_t sent = 0; sent < frames && !stop.load(); sent += piece_frames) {
      if (!on_audio(piece.data(), std::min(piece_frames, frames - sent))) {
        audio_accepted = false;
        return std::string("audio refused");
      }
    }
    return std::nullopt;
  }
};

// A sink that accepts any format and does nothing when run, so a test can read the queue
class QueueSink : public AudioTerminal
{
public:
  QueueSink()
  {
    rw_format_ = SFG_FLOAT;
    are_parms_bound_ = true;
  }

  void run(AudioStream *) override {}
};

constexpr int CHUNK_FRAMES = 160;

class TtsEngineTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("tts_engine_test");
  }

  // A registry with one FakeEngine, as provider "fake"; engine_ points to the engine
  std::unique_ptr<TtsEngineRegistry> make_registry(
    std::chrono::steady_clock::duration retry = TtsEngineRegistry::DEFAULT_RETRY_INTERVAL)
  {
    auto engine = new FakeEngine();
    engine_ = engine;
    std::map<std::string, TtsEngineSlot::EnginePtr> engines;
    engines["fake"] = TtsEngineSlot::EnginePtr(engine, [](TtsEngine * e) {delete e;});
    return std::make_unique<TtsEngineRegistry>(*node_, std::move(engines), retry);
  }

  std::unique_ptr<AudioStream> make_stream(std::shared_ptr<TtsEngineSlot> slot)
  {
    return std::make_unique<AudioStream>(
      std::make_unique<TtsSource>(TtsParams{"some words", "", "", ""}, std::move(slot)),
      std::make_unique<QueueSink>(), "tts engine test", CHUNK_FRAMES);
  }

  // Run the stream's source on this thread
  static void run_source(AudioStream & stream)
  {
    AudioStreamTestAccess::source(stream).run(&stream);
  }

  // Pop every queued chunk; the end marker is an empty chunk
  static std::vector<std::vector<uint8_t>> pop_all(AudioStream & stream)
  {
    std::vector<std::vector<uint8_t>> chunks;
    std::vector<uint8_t> chunk;
    while (stream.pop_chunk(chunk)) {
      chunks.push_back(chunk);
    }
    return chunks;
  }

  // Wait until value is true, for at most a second
  static bool wait_for(const std::function<bool()> & value)
  {
    auto deadline = std::chrono::steady_clock::now() + 1s;
    while (!value()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  std::shared_ptr<rclcpp::Node> node_;
  FakeEngine * engine_ = nullptr;
};

}  // namespace

TEST_F(TtsEngineTest, EngineAudioIsQueuedInItsFormat)
{
  auto registry = make_registry();
  auto stream = make_stream(registry->find("fake"));
  run_source(*stream);

  EXPECT_EQ(stream->samplerate(), 16000);
  EXPECT_EQ(stream->channels(), 1);
  auto chunks = pop_all(*stream);
  // 1000 frames: 6 whole chunks, the 40 frames left over, and the end marker
  ASSERT_EQ(chunks.size(), 8u);
  for (std::size_t i = 0; i < 6; i++) {
    EXPECT_EQ(chunks[i].size(), CHUNK_FRAMES * sizeof(float));
  }
  EXPECT_EQ(chunks[6].size(), 40 * sizeof(float));
  EXPECT_TRUE(chunks[7].empty());
  EXPECT_EQ(engine_->init_calls.load(), 1);
}

TEST_F(TtsEngineTest, StereoFormat)
{
  auto registry = make_registry();
  engine_->format = {48000, 2, TtsSampleFormat::S16};
  engine_->frames = CHUNK_FRAMES;
  auto stream = make_stream(registry->find("fake"));
  run_source(*stream);

  EXPECT_EQ(stream->samplerate(), 48000);
  EXPECT_EQ(stream->channels(), 2);
  auto chunks = pop_all(*stream);
  ASSERT_EQ(chunks.size(), 2u);
  EXPECT_EQ(chunks[0].size(), CHUNK_FRAMES * 2 * sizeof(float));
}

TEST_F(TtsEngineTest, EngineInitializedOnce)
{
  auto registry = make_registry();
  for (int i = 0; i < 2; i++) {
    auto stream = make_stream(registry->find("fake"));
    run_source(*stream);
  }
  EXPECT_EQ(engine_->init_calls.load(), 1);
  EXPECT_EQ(engine_->synth_calls.load(), 2);
}

TEST_F(TtsEngineTest, FailedInitializationRetriedAfterInterval)
{
  auto registry = make_registry(100ms);
  engine_->init_error = "no model";
  auto slot = registry->find("fake");
  std::atomic<bool> stop{false};

  EXPECT_EQ(slot->ensure_ready(stop), std::optional<std::string>("no model"));
  // Within the retry interval the error is returned without trying again
  auto stream = make_stream(slot);
  run_source(*stream);
  auto chunks = pop_all(*stream);
  ASSERT_EQ(chunks.size(), 1u);
  EXPECT_TRUE(chunks[0].empty()) << "only the end marker";
  EXPECT_EQ(engine_->init_calls.load(), 1);
  EXPECT_EQ(engine_->synth_calls.load(), 0);

  std::this_thread::sleep_for(120ms);
  engine_->init_error.reset();
  EXPECT_EQ(slot->ensure_ready(stop), std::nullopt);
  EXPECT_EQ(engine_->init_calls.load(), 2);
  EXPECT_EQ(slot->ensure_ready(stop), std::nullopt);
  EXPECT_EQ(engine_->init_calls.load(), 2);
}

TEST_F(TtsEngineTest, InitializeExceptionIsAFailure)
{
  auto registry = make_registry();
  engine_->init_throws = true;
  std::atomic<bool> stop{false};
  auto result = registry->find("fake")->ensure_ready(stop);
  ASSERT_TRUE(result.has_value());
  EXPECT_NE(result->find("model file missing"), std::string::npos) << *result;
}

TEST_F(TtsEngineTest, UnplayableFormatStopsEngine)
{
  auto registry = make_registry();
  engine_->format = {12345, 1, TtsSampleFormat::S16};
  auto stream = make_stream(registry->find("fake"));
  run_source(*stream);

  EXPECT_FALSE(engine_->format_accepted.load());
  auto chunks = pop_all(*stream);
  ASSERT_EQ(chunks.size(), 1u);
  EXPECT_TRUE(chunks[0].empty());
}

TEST_F(TtsEngineTest, AudioBeforeFormatStopsEngine)
{
  auto registry = make_registry();
  engine_->send_format = false;
  auto stream = make_stream(registry->find("fake"));
  run_source(*stream);

  EXPECT_FALSE(engine_->audio_accepted.load());
  auto chunks = pop_all(*stream);
  ASSERT_EQ(chunks.size(), 1u);
  EXPECT_TRUE(chunks[0].empty());
}

TEST_F(TtsEngineTest, CallsSerializedUnlessThreadSafe)
{
  for (bool safe : {false, true}) {
    auto registry = make_registry();
    engine_->safe = safe;
    engine_->frames = CHUNK_FRAMES;
    engine_->delay = 50ms;
    auto first = make_stream(registry->find("fake"));
    auto second = make_stream(registry->find("fake"));
    std::thread first_thread(run_source, std::ref(*first));
    std::thread second_thread(run_source, std::ref(*second));
    first_thread.join();
    second_thread.join();

    EXPECT_EQ(engine_->synth_calls.load(), 2);
    EXPECT_EQ(engine_->max_running.load(), safe ? 2 : 1) << "thread_safe " << safe;
  }
}

TEST_F(TtsEngineTest, ShutdownWakesStreamWaitingForEngine)
{
  auto registry = make_registry();
  engine_->block_until_stop = true;
  auto first = make_stream(registry->find("fake"));
  auto second = make_stream(registry->find("fake"));

  auto first_done = std::async(std::launch::async, run_source, std::ref(*first));
  ASSERT_TRUE(wait_for([&] {return engine_->running.load() == 1;}));
  auto second_done = std::async(std::launch::async, run_source, std::ref(*second));
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(second_done.wait_for(0ms), std::future_status::timeout)
    << "the second stream should wait for the engine";

  // Stopping the waiting stream ends it without it using the engine
  second->request_shutdown();
  EXPECT_EQ(second_done.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(engine_->synth_calls.load(), 1);

  // Stopping the first stream wakes the engine, which sees its stop flag
  first->request_shutdown();
  EXPECT_EQ(first_done.wait_for(1s), std::future_status::ready);
  EXPECT_GT(engine_->wakes.load(), 0);
}

TEST_F(TtsEngineTest, ShutdownWakesStreamWaitingForInitialization)
{
  auto registry = make_registry();
  engine_->init_release = false;
  auto slot = registry->find("fake");

  std::atomic<bool> never{false};
  auto initialized = std::async(std::launch::async, [&] {return slot->ensure_ready(never);});
  ASSERT_TRUE(wait_for([&] {return engine_->init_calls.load() == 1;}));

  auto stream = make_stream(slot);
  auto stream_done = std::async(std::launch::async, run_source, std::ref(*stream));
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(stream_done.wait_for(0ms), std::future_status::timeout);
  stream->request_shutdown();
  EXPECT_EQ(stream_done.wait_for(1s), std::future_status::ready);

  engine_->init_release = true;
  engine_->init_release.notify_all();
  EXPECT_EQ(initialized.get(), std::nullopt);
  EXPECT_EQ(engine_->init_calls.load(), 1);
  EXPECT_EQ(engine_->synth_calls.load(), 0);
}

TEST_F(TtsEngineTest, InvalidNamesIgnored)
{
  std::map<std::string, TtsEngineSlot::EnginePtr> engines;
  for (const char * name : {"espeak", "flite", "piper", "bad/name", "ok-name_2"}) {
    engines[name] = TtsEngineSlot::EnginePtr(new FakeEngine(), [](TtsEngine * e) {delete e;});
  }
  TtsEngineRegistry registry(*node_, std::move(engines));
  // No names are reserved: espeak and piper are workers in their own packages, and flite a
  // plugin that may not be built
  EXPECT_EQ(registry.names(),
    (std::vector<std::string>{"espeak", "flite", "ok-name_2", "piper"}));
  ASSERT_NE(registry.find("espeak"), nullptr);
  EXPECT_EQ(registry.find("missing"), nullptr);
  // The node does not declare tts_default_provider, so the default is DEFAULT_PROVIDER
  EXPECT_EQ(registry.default_provider(), "flite");
  EXPECT_EQ(registry.find(""), registry.find("flite"));
}

TEST(TtsEngineRegistryDefault, ChooseDefaultProvider)
{
  auto choose = TtsEngineRegistry::choose_default_provider;
  const std::vector<std::string> names{"espeak", "kitten", "openai", "piper", "tone"};
  // An empty parameter: the first worker in name order, never a plugin or a template
  EXPECT_EQ(choose("", {"piper", "kitten"}, names), "kitten");
  EXPECT_EQ(choose("", {"espeak", "piper"}, names), "espeak");
  EXPECT_EQ(choose("", {}, names), "") << "no worker: no default, not tone or openai";
  // A parameter names any installed provider, or none
  EXPECT_EQ(choose("openai", {"espeak"}, names), "openai");
  EXPECT_EQ(choose("tone", {}, names), "tone");
  EXPECT_EQ(choose("missing", {"piper", "espeak"}, names), "espeak") << "falls back to a worker";
  EXPECT_EQ(choose("missing", {}, names), "") << "nothing to fall back to";
}

TEST_F(TtsEngineTest, DefaultProviderParameter)
{
  auto make_node = [](const std::string & value) {
      return std::make_shared<rclcpp::Node>("tts_default_test", rclcpp::NodeOptions()
               .parameter_overrides({{TtsEngineRegistry::DEFAULT_PROVIDER_PARAMETER, value}})
               .automatically_declare_parameters_from_overrides(true));
    };
  auto make_engines = [] {
      std::map<std::string, TtsEngineSlot::EnginePtr> engines;
      for (const char * name : {"espeak", "piper"}) {
        engines[name] = TtsEngineSlot::EnginePtr(new FakeEngine(), [](TtsEngine * e) {delete e;});
      }
      return engines;
    };
  auto chosen = make_node("espeak");
  TtsEngineRegistry registry(*chosen, make_engines());
  EXPECT_EQ(registry.default_provider(), "espeak") << "the parameter overrides flite";
  ASSERT_NE(registry.find(""), nullptr);
  EXPECT_EQ(registry.find(""), registry.find("espeak"));

  auto empty = make_node("");
  TtsEngineRegistry first_worker(*empty, make_engines());
  EXPECT_EQ(first_worker.default_provider(), "") << "empty: a worker, and these are not workers";

  auto missing = make_node("missing");
  TtsEngineRegistry without(*missing, make_engines());
  EXPECT_EQ(without.default_provider(), "");
  EXPECT_EQ(without.find(""), nullptr);
}

// The installed "tone" plugin, through pluginlib
TEST_F(TtsEngineTest, PluginlibFindsToneEngine)
{
  TtsEngineRegistry registry(*node_);
  auto slot = registry.find("tone");
  ASSERT_NE(slot, nullptr) << "the tone engine plugin should be installed";
  auto stream = std::make_unique<AudioStream>(
    std::make_unique<TtsSource>(TtsParams{"two words", "880", "", ""}, slot),
    std::make_unique<QueueSink>(), "tone test", CHUNK_FRAMES);
  run_source(*stream);

  EXPECT_EQ(stream->samplerate(), 8000);
  EXPECT_EQ(stream->channels(), 1);
  std::size_t samples = 0;
  for (const auto & chunk : pop_all(*stream)) {
    samples += chunk.size() / sizeof(float);
  }
  EXPECT_EQ(samples, 2u * 1600u) << "0.2 s for each word at 8000 Hz";
}

#ifdef AUDIO2_STREAM_FLITE
// The installed "flite" plugin, built when libflite was found. Its audio is read straight from
// the engine: speech is longer than an AudioStream's queue holds.
TEST_F(TtsEngineTest, PluginlibFindsFliteEngine)
{
  TtsEngineRegistry registry(*node_);
  auto slot = registry.find("flite");
  ASSERT_NE(slot, nullptr) << "the flite engine plugin should be installed";
  std::atomic<bool> stop{false};
  ASSERT_EQ(slot->ensure_ready(stop), std::nullopt);

  TtsAudioFormat format;
  int format_calls = 0;
  std::size_t samples = 0;
  int pieces = 0;
  int peak = 0;
  // Two sentences, synthesized as two utterances
  auto result = slot->engine().synthesize(
    TtsParams{"Hello there. How are you?", "slt", "", ""},
    [&](const TtsAudioFormat & f) {format = f; format_calls++; return true;},
    [&](const void * data, std::size_t frames) {
      const auto * s16 = static_cast<const int16_t *>(data);
      for (std::size_t i = 0; i < frames; i++) {
        peak = std::max(peak, std::abs(static_cast<int>(s16[i])));
      }
      samples += frames;
      pieces++;
      return true;
    }, stop);
  EXPECT_EQ(result, std::nullopt);
  EXPECT_EQ(format_calls, 1);
  EXPECT_EQ(format.samplerate, 16000) << "the slt voice is 16 kHz";
  EXPECT_EQ(format.channels, 1);
  EXPECT_EQ(format.sample_format, TtsSampleFormat::S16);
  EXPECT_GT(samples, 16000u) << "more than a second of speech";
  EXPECT_LT(samples, 16000u * 5) << "less than five seconds of speech";
  EXPECT_GT(pieces, 2) << "audio streamed in pieces";
  EXPECT_GT(peak, 1000) << "speech, not silence";

  auto voices = slot->engine().voices();
  EXPECT_NE(std::find(voices.begin(), voices.end(), "slt"), voices.end());
}

TEST_F(TtsEngineTest, FliteUnknownVoiceIsAnError)
{
  TtsEngineRegistry registry(*node_);
  auto slot = registry.find("flite");
  ASSERT_NE(slot, nullptr);
  std::atomic<bool> stop{false};
  ASSERT_EQ(slot->ensure_ready(stop), std::nullopt);
  bool format_called = false;
  auto result = slot->engine().synthesize(
    TtsParams{"Hello.", "no-such-voice", "", ""},
    [&](const TtsAudioFormat &) {format_called = true; return true;},
    [](const void *, std::size_t) {return true;}, stop);
  ASSERT_TRUE(result.has_value());
  EXPECT_NE(result->find("no-such-voice"), std::string::npos) << *result;
  EXPECT_FALSE(format_called);
}

TEST_F(TtsEngineTest, FliteStopsWhenAudioIsRefused)
{
  TtsEngineRegistry registry(*node_);
  auto slot = registry.find("flite");
  ASSERT_NE(slot, nullptr);
  std::atomic<bool> stop{false};
  ASSERT_EQ(slot->ensure_ready(stop), std::nullopt);
  int audio_calls = 0;
  auto result = slot->engine().synthesize(
    TtsParams{"One sentence. Another sentence. And a third one.", "", "", ""},
    [](const TtsAudioFormat &) {return true;},
    [&](const void *, std::size_t) {audio_calls++; return false;}, stop);
  EXPECT_EQ(result, std::nullopt);
  EXPECT_EQ(audio_calls, 1) << "no audio after the first piece is refused";
}

TEST_F(TtsEngineTest, FliteStopsWhenStopIsSet)
{
  TtsEngineRegistry registry(*node_);
  auto slot = registry.find("flite");
  ASSERT_NE(slot, nullptr);
  std::atomic<bool> stop{false};
  ASSERT_EQ(slot->ensure_ready(stop), std::nullopt);
  int audio_calls = 0;
  auto result = slot->engine().synthesize(
    TtsParams{"One sentence. Another sentence. And a third one.", "", "", ""},
    [](const TtsAudioFormat &) {return true;},
    [&](const void *, std::size_t) {audio_calls++; stop = true; return true;}, stop);
  EXPECT_EQ(result, std::nullopt);
  EXPECT_EQ(audio_calls, 1) << "no audio after stop is set";

  // Stopped before it starts: no audio, and no error
  audio_calls = 0;
  result = slot->engine().synthesize(
    TtsParams{"Hello.", "", "", ""},
    [](const TtsAudioFormat &) {return true;},
    [&](const void *, std::size_t) {audio_calls++; return true;}, stop);
  EXPECT_EQ(result, std::nullopt);
  EXPECT_EQ(audio_calls, 0);
}
#endif

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
