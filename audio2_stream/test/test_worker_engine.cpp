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

// Tests of WorkerEngine and worker discovery, against test/integration/fake_tts_worker.py

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/TtsEngineRegistry.hpp"
#include "nlohmann/json.hpp"
#include "WorkerEngine.hpp"
#include "stream_test_access.hpp"

using audio2_stream::TtsAudioFormat;
using audio2_stream::TtsEngineRegistry;
using audio2_stream::TtsParams;
using audio2_stream::TtsSampleFormat;
using audio2_stream::WorkerEngine;
using namespace std::chrono_literals;

namespace
{

constexpr std::size_t FRAMES_PER_WORD = 1600;

void set_env(const char * name, const std::string & value)
{
#ifdef _WIN32
  _putenv_s(name, value.c_str());
#else
  setenv(name, value.c_str(), 1);
#endif
}

void unset_env(const char * name)
{
#ifdef _WIN32
  _putenv_s(name, "");
#else
  unsetenv(name);
#endif
}

// What one synthesize() call delivered
struct Result
{
  std::optional<std::string> error;
  std::optional<TtsAudioFormat> format;
  std::size_t frames = 0;
  std::size_t pieces = 0;
  std::chrono::steady_clock::duration took{};
};

class WorkerEngineTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("worker_engine_test");
  }

  static std::vector<std::string> worker_argv()
  {
    return {PYTHON_EXECUTABLE, FAKE_TTS_WORKER};
  }

  std::unique_ptr<WorkerEngine> make_engine()
  {
    auto engine = std::make_unique<WorkerEngine>(worker_argv(), 20s);
    auto error = engine->initialize(*node_, "fake");
    EXPECT_EQ(error, std::nullopt) << *error;
    return engine;
  }

  // Synthesize text with voice. on_audio, if set, decides whether to continue after each piece.
  static Result synthesize(
    WorkerEngine & engine, const std::string & voice, const std::string & text,
    const std::atomic<bool> & stop,
    const std::function<bool(std::size_t pieces)> & keep_going = nullptr)
  {
    Result result;
    auto start = std::chrono::steady_clock::now();
    result.error = engine.synthesize(
      TtsParams{text, voice, "", ""},
      [&](const TtsAudioFormat & format) {
        result.format = format;
        return format.samplerate != 12345;  // As the stream would refuse it
      },
      [&](const void *, std::size_t frames) {
        result.frames += frames;
        result.pieces++;
        return keep_going ? keep_going(result.pieces) : true;
      },
      stop);
    result.took = std::chrono::steady_clock::now() - start;
    return result;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::atomic<bool> no_stop_{false};
};

}  // namespace

TEST_F(WorkerEngineTest, ReportsVoices)
{
  auto engine = make_engine();
  auto voices = engine->voices();
  EXPECT_NE(std::find(voices.begin(), voices.end(), "tone"), voices.end());
}

TEST_F(WorkerEngineTest, SynthesizesAudio)
{
  auto engine = make_engine();
  // The worker's stray prints to stdout must not corrupt the frames
  auto result = synthesize(*engine, "", "three short words", no_stop_);
  EXPECT_EQ(result.error, std::nullopt) << *result.error;
  ASSERT_TRUE(result.format);
  EXPECT_EQ(result.format->samplerate, 16000);
  EXPECT_EQ(result.format->channels, 1);
  EXPECT_EQ(result.format->sample_format, TtsSampleFormat::S16);
  EXPECT_EQ(result.frames, 3 * FRAMES_PER_WORD);
  EXPECT_GT(result.pieces, 1u) << "audio should arrive in pieces";
}

TEST_F(WorkerEngineTest, WorkerServesSeveralRequests)
{
  auto engine = make_engine();
  for (int i = 0; i < 3; i++) {
    auto result = synthesize(*engine, "", "again", no_stop_);
    EXPECT_EQ(result.error, std::nullopt) << *result.error;
    EXPECT_EQ(result.frames, FRAMES_PER_WORD);
  }
}

TEST_F(WorkerEngineTest, StereoFrames)
{
  auto engine = make_engine();
  auto result = synthesize(*engine, "stereo", "one", no_stop_);
  EXPECT_EQ(result.error, std::nullopt) << *result.error;
  ASSERT_TRUE(result.format);
  EXPECT_EQ(result.format->channels, 2);
  EXPECT_EQ(result.frames, FRAMES_PER_WORD);
}

TEST_F(WorkerEngineTest, NumpyPiecesConverted)
{
  auto engine = make_engine();
  auto result = synthesize(*engine, "numpy", "one two", no_stop_);
  if (result.error && result.error->find("numpy") != std::string::npos) {
    GTEST_SKIP() << "NumPy is not installed: " << *result.error;
  }
  EXPECT_EQ(result.error, std::nullopt) << *result.error;
  EXPECT_EQ(result.frames, 2 * FRAMES_PER_WORD);
}

TEST_F(WorkerEngineTest, EngineErrorReported)
{
  auto engine = make_engine();
  auto result = synthesize(*engine, "error", "anything", no_stop_);
  EXPECT_EQ(result.error, std::optional<std::string>("bad voice"));
  // The worker carries on
  EXPECT_EQ(synthesize(*engine, "", "fine", no_stop_).error, std::nullopt);
}

TEST_F(WorkerEngineTest, RefusedFormatCancels)
{
  auto engine = make_engine();
  auto result = synthesize(*engine, "badrate", "one two three", no_stop_);
  EXPECT_EQ(result.frames, 0u);
  EXPECT_EQ(synthesize(*engine, "", "fine", no_stop_).frames, FRAMES_PER_WORD);
}

TEST_F(WorkerEngineTest, RefusedAudioCancels)
{
  auto engine = make_engine();
  auto result = synthesize(*engine, "endless", "x", no_stop_,
      [](std::size_t pieces) {return pieces < 5;});
  EXPECT_EQ(result.error, std::nullopt) << *result.error;
  EXPECT_EQ(result.pieces, 5u) << "no audio is delivered after it is refused";
  EXPECT_LT(result.took, 2s);
  EXPECT_EQ(synthesize(*engine, "", "fine", no_stop_).frames, FRAMES_PER_WORD);
}

TEST_F(WorkerEngineTest, StopCancels)
{
  auto engine = make_engine();
  std::atomic<bool> stop{false};
  std::thread stopper([&] {
      std::this_thread::sleep_for(200ms);
      stop.store(true);
      engine->wake();
    });
  auto result = synthesize(*engine, "endless", "x", stop);
  stopper.join();
  EXPECT_GT(result.pieces, 0u);
  EXPECT_LT(result.took, 2s);
  EXPECT_EQ(synthesize(*engine, "", "fine", no_stop_).frames, FRAMES_PER_WORD);
}

TEST_F(WorkerEngineTest, CrashedWorkerRestarted)
{
  auto engine = make_engine();
  auto result = synthesize(*engine, "crash", "one two three", no_stop_);
  ASSERT_TRUE(result.error);
  EXPECT_NE(result.error->find("exited"), std::string::npos) << *result.error;
  auto next = synthesize(*engine, "", "fine", no_stop_);
  EXPECT_EQ(next.error, std::nullopt) << *next.error;
  EXPECT_EQ(next.frames, FRAMES_PER_WORD);
}

TEST_F(WorkerEngineTest, WorkerIgnoringCancelIsRestarted)
{
  auto engine = make_engine();
  std::atomic<bool> stop{false};
  std::thread stopper([&] {
      std::this_thread::sleep_for(200ms);
      stop.store(true);
      engine->wake();
    });
  auto result = synthesize(*engine, "hang", "x", stop);
  stopper.join();
  ASSERT_TRUE(result.error);
  EXPECT_LT(result.took, WorkerEngine::STOP_TIMEOUT + 3s);
  EXPECT_EQ(synthesize(*engine, "", "fine", no_stop_).frames, FRAMES_PER_WORD);
}

TEST_F(WorkerEngineTest, StartFailureReported)
{
  set_env("FAKE_TTS_WORKER_FAIL_START", "1");
  WorkerEngine engine(worker_argv(), 20s);
  auto error = engine.initialize(*node_, "fake");
  unset_env("FAKE_TTS_WORKER_FAIL_START");
  ASSERT_TRUE(error);
  EXPECT_EQ(*error, "model missing");
}

TEST_F(WorkerEngineTest, MissingProgramReported)
{
  WorkerEngine engine({"/nonexistent/tts_worker"}, 5s);
  auto error = engine.initialize(*node_, "missing");
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("worker"), std::string::npos) << *error;
}

TEST_F(WorkerEngineTest, SlowStartTimesOut)
{
  // A program that never sends a hello
#ifdef _WIN32
  GTEST_SKIP() << "needs a POSIX sleep program";
#else
  WorkerEngine engine({"sleep", "30"}, 300ms);
  auto start = std::chrono::steady_clock::now();
  auto error = engine.initialize(*node_, "sleepy");
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("not ready"), std::string::npos) << *error;
  EXPECT_LT(std::chrono::steady_clock::now() - start, 5s);
#endif
}

// Discovery through the ament index, and the whole path through TtsSource
TEST_F(WorkerEngineTest, RegistryFindsRegisteredWorkers)
{
  auto prefix = std::filesystem::temp_directory_path() /
    ("audio2_worker_test_" + std::to_string(std::chrono::steady_clock::now()
    .time_since_epoch().count()));
  auto index = prefix / "share/ament_index/resource_index" /
    TtsEngineRegistry::WORKER_RESOURCE_TYPE;
  std::filesystem::create_directories(index);
  std::ofstream(index / "fake-worker") << nlohmann::json{
    {"executable", PYTHON_EXECUTABLE}, {"args", {FAKE_TTS_WORKER}}}.dump();
  std::ofstream(index / "broken-worker") << R"({"executable": "lib/none/missing"})";
  std::ofstream(index / "tone") << R"({"executable": "lib/none/missing"})";

  const char * old_path = std::getenv("AMENT_PREFIX_PATH");
  std::string saved = old_path ? old_path : "";
#ifdef _WIN32
  const char * separator = ";";
#else
  const char * separator = ":";
#endif
  set_env("AMENT_PREFIX_PATH", prefix.string() + (saved.empty() ? "" : separator + saved));
  auto registry = std::make_unique<TtsEngineRegistry>(*node_);
  set_env("AMENT_PREFIX_PATH", saved);

  std::atomic<bool> stop{false};
  // The worker registered as tone, whose program does not exist, must not replace the tone
  // engine plugin, which initializes without error
  auto tone = registry->find("tone");
  ASSERT_NE(tone, nullptr);
  EXPECT_EQ(tone->ensure_ready(stop), std::nullopt) << "plugins take precedence over workers";
  auto broken = registry->find("broken-worker");
  ASSERT_NE(broken, nullptr);
  auto broken_error = broken->ensure_ready(stop);
  ASSERT_TRUE(broken_error);
  EXPECT_NE(broken_error->find("does not exist"), std::string::npos) << *broken_error;

  auto slot = registry->find("fake-worker");
  ASSERT_NE(slot, nullptr);
  auto stream = std::make_unique<AudioStream>(
    std::make_unique<TtsSource>(TtsParams{"two words", "", "", ""}, slot),
    nullptr, "worker test", 160);
  AudioStreamTestAccess::source(*stream).run(stream.get());
  EXPECT_EQ(stream->samplerate(), 16000);
  std::size_t samples = 0;
  std::vector<uint8_t> chunk;
  while (stream->pop_chunk(chunk)) {
    samples += chunk.size() / sizeof(float);
  }
  EXPECT_EQ(samples, 2 * FRAMES_PER_WORD);

  registry.reset();
  slot.reset();
  broken.reset();
  stream.reset();
  std::filesystem::remove_all(prefix);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
