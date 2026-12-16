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

#include <gtest/gtest.h>
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/IAudioDeviceProxy.hpp"
#include "stream_test_access.hpp"
#ifdef _WIN32
#include "audio2_stream/WasapiProxyImpl.hpp"
#elif defined(__APPLE__)
#include "audio2_stream/CoreAudioProxyImpl.hpp"
#endif
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <thread>
#include <chrono>

/**
 * Test fixture for DeviceSink/DeviceSource tests using the platform's audio backend.
 * On Linux this is the ALSA 'null' device, which accepts all writes and returns silence on reads.
 * On Windows and macOS it is the default WASAPI endpoint or Core Audio device, so tests are
 * skipped on machines without one.
 */
class DeviceTerminalTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
        // Initialize ROS node for testing
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void TearDown() override
  {
        // Cleanup happens automatically
  }

#if defined(_WIN32) || defined(__APPLE__)
  static constexpr const char * TEST_DEVICE = "default";
#else
    // ALSA 'null' device name for testing
  static constexpr const char * TEST_DEVICE = "null";
#endif
};

// Skip when the test device does not exist (Windows or macOS machines without that kind of
// device)
#ifdef _WIN32
#define REQUIRE_TEST_DEVICE(direction) \
  if (WasapiProxyImpl::list_device_names(direction).empty()) { \
    GTEST_SKIP() << "No active WASAPI endpoint for this direction"; \
  }
#elif defined(__APPLE__)
#define REQUIRE_TEST_DEVICE(direction) \
  if (CoreAudioProxyImpl::list_device_names(direction).empty()) { \
    GTEST_SKIP() << "No Core Audio device for this direction"; \
  }
#else
#define REQUIRE_TEST_DEVICE(direction)
#endif

// Shuts the stream down on scope exit, so a failed ASSERT cannot leave stream threads waiting
struct StreamShutdownGuard
{
  AudioStream * stream;
  ~StreamShutdownGuard()
  {
    stream->shutdown();
  }
};

/**
 * Test that DeviceSink can be created with the test device and opens successfully.
 */
TEST_F(DeviceTerminalTest, DeviceSinkOpenSuccess)
{
    REQUIRE_TEST_DEVICE(AudioDirection::Playback);
    // TODO(rkent): need to set sink channel, samplerate, and format.
    auto sink = std::make_unique<DeviceSink>(TEST_DEVICE, make_default_device_proxy());
    auto psink = sink.get();  // Store raw pointer for later use in test

    // Create a simple audio stream with test data
    auto stream = std::make_unique<AudioStream>(
        nullptr,  // No source
        std::move(sink),
        "test_stream",
        100  // Small queue frames for testing
    );
    StreamShutdownGuard guard{stream.get()};

    // Start the stream
    printf("Starting stream for DeviceSinkOpenSuccess test\n");
    stream->start();
    printf("Stream started for DeviceSinkOpenSuccess test\n");
    auto result = psink->open(AudioDirection::Playback, stream.get());

    EXPECT_FALSE(result.has_value()) << "Open should succeed: " <<
    (result.has_value() ? *result : "");
}

/**
 * Test that DeviceSink handles open failure correctly (using non-existent device).
 */
TEST_F(DeviceTerminalTest, DeviceSinkOpenFailure)
{
    // Use a non-existent device name
    auto sink = std::make_unique<DeviceSink>("nonexistent_audio_device_12345",
      make_default_device_proxy());
    auto psink = sink.get();  // Store raw pointer for later use in test
        // Create a simple audio stream with test data
    auto stream = std::make_unique<AudioStream>(
        nullptr,  // No source
        std::move(sink),
        "test_stream",
        100  // Small queue frames for testing
    );
    StreamShutdownGuard guard{stream.get()};

    // Start the stream
    stream->start();

    auto result = psink->open(AudioDirection::Playback, stream.get());

    ASSERT_TRUE(result.has_value()) << "Open should fail with non-existent device";
    EXPECT_FALSE(result->empty()) << "Error message should not be empty";
}

/**
 * Test that DeviceSink writes audio data correctly to the test device.
 */
TEST_F(DeviceTerminalTest, DeviceSinkWriteAudioData)
{
    REQUIRE_TEST_DEVICE(AudioDirection::Playback);
    auto sink = std::make_unique<DeviceSink>(TEST_DEVICE, make_default_device_proxy());
    auto psink = sink.get();  // Store raw pointer for later use in test

    // Create a simple audio stream with test data
    auto stream = std::make_unique<AudioStream>(
        nullptr,  // No source
        std::move(sink),
        "test_stream",
        100  // Small queue frames for testing
    );
    StreamShutdownGuard guard{stream.get()};

    // Start the stream
    stream->start();
    auto result = psink->open(AudioDirection::Playback, stream.get());
    ASSERT_FALSE(result.has_value()) << "Open should succeed: " <<
    (result.has_value() ? *result : "");

    // Push some silent test audio data to the queue. Silence, since on Windows this plays
    // through a real device.
    std::vector<uint8_t> test_data(100 * 2 * 2, 0);  // 100 frames, 2 channels, 2 bytes per sample
    stream->push_chunk(test_data);

    // Let it run briefly to allow writes to the device
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Test passes if no crash occurs
    SUCCEED();
}

/**
 * Test that DeviceSource can read audio data from the test device.
 */
TEST_F(DeviceTerminalTest, DeviceSourceReadAudioData)
{
    REQUIRE_TEST_DEVICE(AudioDirection::Capture);
    auto source = std::make_unique<DeviceSource>(TEST_DEVICE, make_default_device_proxy());
    auto psource = source.get();  // Store raw pointer for later use in test

    // Create a simple audio stream
    auto stream = std::make_unique<AudioStream>(
        std::move(source),
        nullptr,  // No sink
        "test_stream",
        100  // Small queue frames for testing
    );
    StreamShutdownGuard guard{stream.get()};

    auto result = psource->open(AudioDirection::Capture, stream.get());
    ASSERT_FALSE(result.has_value()) << "Open should succeed: " <<
    (result.has_value() ? *result : "");

    // Start the stream
    stream->start();

    // Let it run briefly
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Verify that data was pushed to the queue from the device
    EXPECT_GT(stream->queued_chunks(),
    0u) << "Queue should have data from device reads";
}

/**
 * Test a complete source-to-sink path using the test device for both.
 */
TEST_F(DeviceTerminalTest, SourceToSinkComplete)
{
    REQUIRE_TEST_DEVICE(AudioDirection::Capture);
    REQUIRE_TEST_DEVICE(AudioDirection::Playback);
    // Create source (capture from the test device)
    auto source = std::make_unique<DeviceSource>(TEST_DEVICE, make_default_device_proxy());
    auto psource = source.get();  // Store raw pointer for later use in test

    // Create sink (playback to the test device)
    auto sink = std::make_unique<DeviceSink>(TEST_DEVICE, make_default_device_proxy());
    auto psink = sink.get();  // Store raw pointer for later use in test

    // Create stream with both source and sink
    auto stream = std::make_unique<AudioStream>(
        std::move(source),
        std::move(sink),
        "test_stream",
        100
    );
    StreamShutdownGuard guard{stream.get()};

    // Open both devices before starting the threads. Once the source pushes audio, the sink
    // thread opens its device itself if it is not open, which would race with an open here.
    auto source_result = psource->open(AudioDirection::Capture, stream.get());
    ASSERT_FALSE(source_result.has_value()) << "Source open should succeed";
    auto sink_result = psink->open(AudioDirection::Playback, stream.get());
    ASSERT_FALSE(sink_result.has_value()) << "Sink open should succeed";
    stream->start();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Test passes if no crash occurs - data flows from source to sink
    SUCCEED();
}

// A playback device that records the float samples written to it
class RecordingProxy : public IAudioDeviceProxy
{
public:
  explicit RecordingProxy(std::shared_ptr<std::vector<float>> written)
  : written_(std::move(written)) {}

  std::optional<std::string> open(DeviceParams & params, AudioDirection) override
  {
    params.format = SampleFormat::Float;
    return std::nullopt;
  }
  void close() override {}
  int write(int samples, void * data, int, const std::atomic<bool> *) override
  {
    const float * values = static_cast<const float *>(data);
    std::lock_guard<std::mutex> lock(mutex_);
    written_->insert(written_->end(), values, values + samples);
    return samples;
  }
  int read(int, void *, int, const std::atomic<bool> *) override {return 0;}
  bool is_open() const override {return true;}
  std::string device_name() const override {return "recording";}
  std::string get_error() const override {return "";}
  SampleFormat get_format() const override {return SampleFormat::Float;}

  std::size_t size()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return written_->size();
  }

private:
  std::shared_ptr<std::vector<float>> written_;
  std::mutex mutex_;
};

// Runs a stream with no source into a DeviceSink on a RecordingProxy
struct FadeFixture
{
  std::shared_ptr<std::vector<float>> written = std::make_shared<std::vector<float>>();
  RecordingProxy * proxy;
  std::unique_ptr<AudioStream> stream;
  int chunk_frames = 480;

  FadeFixture()
  {
    auto recording = std::make_unique<RecordingProxy>(written);
    proxy = recording.get();
    stream = std::make_unique<AudioStream>(nullptr,
        std::make_unique<DeviceSink>("recording", std::move(recording)), "fade_test",
        chunk_frames);
    EXPECT_FALSE(stream->fix_parms().has_value());
  }

  // A chunk with every sample equal to value
  void push(float value, bool notify = true)
  {
    std::vector<float> samples(static_cast<std::size_t>(chunk_frames) * stream->channels(),
      value);
    std::vector<uint8_t> chunk(samples.size() * sizeof(float));
    std::memcpy(chunk.data(), samples.data(), chunk.size());
    if (notify) {
      ASSERT_TRUE(stream->push_chunk(chunk));
    } else {
      ASSERT_TRUE(AudioStreamTestAccess::push_quietly(*stream, chunk));
    }
  }

  void wait_for_samples(std::size_t samples)
  {
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (proxy->size() < samples && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_GE(proxy->size(), samples);
  }

  // The largest change between consecutive frames after the first chunk began
  float max_step() const
  {
    float step = 0.0f;
    for (std::size_t i = stream->channels(); i < written->size(); ++i) {
      step = std::max(step, std::fabs((*written)[i] - (*written)[i - stream->channels()]));
    }
    return step;
  }

  std::size_t fade_frames() const
  {
    return std::min(chunk_frames, stream->samplerate() * FADE_OUT_MS / 1000);
  }
};

/**
 * Test that a stopped stream fades its next queued audio out rather than stepping to silence.
 */
TEST(DeviceSinkFade, StoppedStreamFadesOut)
{
  FadeFixture f;
  f.stream->start();
  f.push(0.5f);
  const std::size_t chunk_samples = f.chunk_frames * f.stream->channels();
  f.wait_for_samples(chunk_samples);
  f.push(0.5f, false);  // Left queued: the stop wakes the sink
  f.stream->shutdown();

  const auto & w = *f.written;
  const std::size_t fade_samples = f.fade_frames() * f.stream->channels();
  ASSERT_GE(w.size(), chunk_samples + fade_samples);
  EXPECT_FLOAT_EQ(w[chunk_samples], 0.5f * (1.0f - 1.0f / f.fade_frames()));
  EXPECT_FLOAT_EQ(w[chunk_samples + fade_samples - 1], 0.0f);
  for (std::size_t i = chunk_samples + fade_samples; i < w.size(); ++i) {
    ASSERT_EQ(w[i], 0.0f) << "at sample " << i;
  }
  EXPECT_LE(f.max_step(), 0.5f / f.fade_frames() + 1e-6f);
}

/**
 * Test that a stream ending on a nonzero sample is ramped down to silence.
 */
TEST(DeviceSinkFade, EndedStreamRampsToSilence)
{
  FadeFixture f;
  f.stream->start();
  f.push(0.5f);
  ASSERT_TRUE(f.stream->push_chunk(std::vector<uint8_t>()));  // End of stream
  const std::size_t chunk_samples = f.chunk_frames * f.stream->channels();
  const std::size_t ramp_frames = f.stream->samplerate() * FADE_OUT_MS / 1000;
  f.wait_for_samples(chunk_samples + ramp_frames * f.stream->channels());
  f.stream->shutdown();

  const auto & w = *f.written;
  EXPECT_FLOAT_EQ(w[chunk_samples], 0.5f * (1.0f - 1.0f / ramp_frames));
  EXPECT_FLOAT_EQ(w[chunk_samples + ramp_frames * f.stream->channels() - 1], 0.0f);
  EXPECT_LE(f.max_step(), 0.5f / ramp_frames + 1e-6f);
}

// A capture device that records a known ramp, one sample after another, in real time. After
// limit samples it records nothing more, waiting until the stream shuts down.
class RampCaptureProxy : public IAudioDeviceProxy
{
public:
  explicit RampCaptureProxy(std::size_t limit)
  : limit_(limit) {}

  static float value(std::size_t i) {return static_cast<float>(i % 1000) * 0.0005f;}

  std::optional<std::string> open(DeviceParams & params, AudioDirection) override
  {
    params.format = SampleFormat::Float;
    samplerate_ = params.samplerate;
    return std::nullopt;
  }
  void close() override {}
  int write(int, void *, int, const std::atomic<bool> *) override {return -1;}
  int read(int samples, void * data, int channels, const std::atomic<bool> * shutdown) override
  {
    if (next_ >= limit_) {
      while (!shutdown->load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return 0;
    }
    samples = static_cast<int>(std::min<std::size_t>(samples, limit_ - next_));
    std::this_thread::sleep_for(std::chrono::microseconds(
        1'000'000LL * samples / channels / samplerate_));
    float * out = static_cast<float *>(data);
    for (int i = 0; i < samples; ++i) {
      out[i] = value(next_++);
    }
    return samples;
  }
  bool is_open() const override {return true;}
  std::string device_name() const override {return "ramp";}
  std::string get_error() const override {return "";}
  SampleFormat get_format() const override {return SampleFormat::Float;}

private:
  std::size_t limit_;
  unsigned int samplerate_ = 16000;
  std::size_t next_ = 0;
};

/**
 * Test that with echo cancellation, a raw output gets the captured audio unchanged, and a
 * reference output the reference, both delayed as much as the cancelled audio.
 */
TEST(DeviceSourceRaw, CopiesAreUncancelledAndAligned)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  constexpr int RATE = 16000;
  constexpr std::size_t CAPTURED = RATE * 3 / 10;  // 300 ms
  auto cancelled = std::make_shared<std::vector<float>>();
  auto raw = std::make_shared<std::vector<float>>();

  auto source = std::make_unique<DeviceSource>("ramp",
      std::make_unique<RampCaptureProxy>(CAPTURED));
  source->config_ranges_->samplerate_values = {RATE};
  source->config_ranges_->channel_values = {1};
  DeviceSource * source_ptr = source.get();
  audio2_stream::EchoCanceller::Options options;
  options.samplerate = RATE;
  options.channels = 1;
  ASSERT_FALSE(source->set_echo_canceller(
      std::make_shared<audio2_stream::EchoReference>(RATE), options).has_value());
  const std::size_t lag = static_cast<std::size_t>(RATE / 100);

  auto raw_proxy = std::make_unique<RecordingProxy>(raw);
  RecordingProxy * raw_recording = raw_proxy.get();
  auto raw_sink = std::make_unique<DeviceSink>("raw", std::move(raw_proxy));
  raw_sink->config_ranges_->samplerate_values = {RATE};
  raw_sink->config_ranges_->channel_values = {1};
  AudioStream raw_stream(nullptr, std::move(raw_sink), "raw", 160);
  ASSERT_FALSE(raw_stream.fix_parms().has_value());
  StreamShutdownGuard raw_guard{&raw_stream};
  ASSERT_FALSE(raw_stream.start().has_value());
  source->set_raw_output(&raw_stream);

  // The reference given to the canceller: nothing is played, so silence, as long as the raw
  auto reference = std::make_shared<std::vector<float>>();
  auto reference_proxy = std::make_unique<RecordingProxy>(reference);
  RecordingProxy * reference_recording = reference_proxy.get();
  auto reference_sink = std::make_unique<DeviceSink>("reference", std::move(reference_proxy));
  reference_sink->config_ranges_->samplerate_values = {RATE};
  reference_sink->config_ranges_->channel_values = {1};
  AudioStream reference_stream(nullptr, std::move(reference_sink), "reference", 160);
  ASSERT_FALSE(reference_stream.fix_parms().has_value());
  StreamShutdownGuard reference_guard{&reference_stream};
  ASSERT_FALSE(reference_stream.start().has_value());
  source->set_reference_output(&reference_stream);

  auto cancelled_proxy = std::make_unique<RecordingProxy>(cancelled);
  RecordingProxy * cancelled_recording = cancelled_proxy.get();
  AudioStream stream(std::move(source),
    std::make_unique<DeviceSink>("cancelled", std::move(cancelled_proxy)),
    "capture", 160);
  StreamShutdownGuard guard{&stream};
  ASSERT_FALSE(source_ptr->open(AudioDirection::Capture, &stream).has_value());
  ASSERT_FALSE(stream.start().has_value());
  // Shutting down discards what the capture stream's sink has not yet written, but not what
  // the other streams' sinks have not: wait until each has written everything captured, so
  // that how far behind each is does not change the lengths compared below
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while ((cancelled_recording->size() < CAPTURED || raw_recording->size() < CAPTURED ||
    reference_recording->size() < CAPTURED) && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  stream.shutdown();
  raw_stream.shutdown();
  reference_stream.shutdown();

  // Raw: one canceller frame of silence, then the ramp exactly
  const std::size_t checked = 2000;
  ASSERT_GE(raw->size(), lag + checked);
  for (std::size_t i = 0; i < lag; ++i) {
    ASSERT_EQ((*raw)[i], 0.0f) << "sample " << i;
  }
  for (std::size_t i = 0; i < checked; ++i) {
    ASSERT_EQ((*raw)[lag + i], RampCaptureProxy::value(i)) << "sample " << i;
  }
  // Cancelled: the same number of chunks, so as long, apart from a fade out at the end
  const double difference = std::fabs(static_cast<double>(raw->size()) -
    static_cast<double>(cancelled->size()));
  EXPECT_LE(difference, RATE * FADE_OUT_MS / 1000);
  // As long as the raw, apart from the fade out the sink gives the raw's last (nonzero) sample
  EXPECT_LE(raw->size() - reference->size(), static_cast<std::size_t>(RATE * FADE_OUT_MS / 1000));
  EXPECT_GE(raw->size(), reference->size());
  EXPECT_TRUE(std::all_of(reference->begin(), reference->end(), [](float v) {return v == 0.0f;}));
}

// A playback device that only takes S16 audio, and records the samples written to it
class S16RecordingProxy : public IAudioDeviceProxy
{
public:
  std::optional<std::string> open(DeviceParams & params, AudioDirection) override
  {
    params.format = SampleFormat::S16;
    return std::nullopt;
  }
  void close() override {}
  int write(int samples, void * data, int, const std::atomic<bool> *) override
  {
    const int16_t * values = static_cast<const int16_t *>(data);
    std::lock_guard<std::mutex> lock(mutex_);
    written_.insert(written_.end(), values, values + samples);
    return samples;
  }
  int read(int, void *, int, const std::atomic<bool> *) override {return -1;}
  bool is_open() const override {return true;}
  std::string device_name() const override {return "s16";}
  std::string get_error() const override {return "";}
  SampleFormat get_format() const override {return SampleFormat::S16;}

  std::vector<int16_t> written()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return written_;
  }

private:
  std::vector<int16_t> written_;
  std::mutex mutex_;
};

// A capture device that only gives S16 audio: limit samples of value, then a read error, as
// when the device is unplugged
class S16CaptureProxy : public IAudioDeviceProxy
{
public:
  S16CaptureProxy(std::size_t limit, int16_t value)
  : limit_(limit), value_(value) {}

  std::optional<std::string> open(DeviceParams & params, AudioDirection) override
  {
    params.format = SampleFormat::S16;
    return std::nullopt;
  }
  void close() override {}
  int write(int, void *, int, const std::atomic<bool> *) override {return -1;}
  int read(int samples, void * data, int, const std::atomic<bool> *) override
  {
    if (next_ >= limit_) {
      return -1;
    }
    samples = static_cast<int>(std::min<std::size_t>(samples, limit_ - next_));
    std::fill_n(static_cast<int16_t *>(data), samples, value_);
    next_ += samples;
    return samples;
  }
  bool is_open() const override {return true;}
  std::string device_name() const override {return "s16 capture";}
  std::string get_error() const override {return next_ >= limit_ ? "device removed" : "";}
  SampleFormat get_format() const override {return SampleFormat::S16;}

private:
  std::size_t limit_;
  int16_t value_;
  std::size_t next_ = 0;
};

/**
 * Test that a sink whose device takes only S16 gets the stream's float audio converted, with
 * full scale and beyond clamped rather than wrapped around.
 */
TEST(DeviceFormat, SinkConvertsFloatToS16)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  constexpr int FRAMES = 480;
  auto proxy = std::make_unique<S16RecordingProxy>();
  S16RecordingProxy * recording = proxy.get();
  auto sink = std::make_unique<DeviceSink>("s16", std::move(proxy));
  sink->config_ranges_->samplerate_values = {16000};
  sink->config_ranges_->channel_values = {1};
  AudioStream stream(nullptr, std::move(sink), "s16 sink", FRAMES);
  ASSERT_FALSE(stream.fix_parms().has_value());
  StreamShutdownGuard guard{&stream};
  ASSERT_FALSE(stream.start().has_value());
  for (float value : {0.5f, 1.0f, -1.5f}) {
    std::vector<float> samples(FRAMES, value);
    std::vector<uint8_t> chunk(samples.size() * sizeof(float));
    std::memcpy(chunk.data(), samples.data(), chunk.size());
    ASSERT_TRUE(stream.push_chunk(chunk));
  }
  stream.end_stream();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!stream.finished() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(stream.finished());

  const auto written = recording->written();
  ASSERT_GE(written.size(), 3u * FRAMES);
  EXPECT_EQ(written[0], 16384);
  EXPECT_EQ(written[FRAMES - 1], 16384);
  EXPECT_EQ(written[FRAMES], 32767);
  EXPECT_EQ(written[2 * FRAMES], -32768);
}

/**
 * Test that a source whose device gives only S16 queues it as float, and that when the device
 * fails the stream ends by itself: its sink plays out what was captured and finishes.
 */
TEST(DeviceFormat, SourceConvertsS16AndEndsStreamOnError)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  constexpr std::size_t CAPTURED = 1600;
  auto written = std::make_shared<std::vector<float>>();
  auto source = std::make_unique<DeviceSource>("s16 capture",
      std::make_unique<S16CaptureProxy>(CAPTURED, 8192));
  source->config_ranges_->samplerate_values = {16000};
  source->config_ranges_->channel_values = {1};
  DeviceSource * source_ptr = source.get();
  auto recording = std::make_unique<RecordingProxy>(written);
  RecordingProxy * recording_ptr = recording.get();
  AudioStream stream(std::move(source),
    std::make_unique<DeviceSink>("recording", std::move(recording)), "s16 capture", 160);
  StreamShutdownGuard guard{&stream};
  ASSERT_FALSE(source_ptr->open(AudioDirection::Capture, &stream).has_value());
  ASSERT_FALSE(stream.start().has_value());
  // Not shut down by the test: the end of capture must end the stream
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!stream.finished() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(stream.finished()) << "The stream did not end after a read error";
  EXPECT_TRUE(stream.source_done());

  ASSERT_GE(recording_ptr->size(), CAPTURED);
  for (std::size_t i = 0; i < CAPTURED; ++i) {
    ASSERT_FLOAT_EQ((*written)[i], 0.25f) << "sample " << i;
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

// What PeriodRecordingProxy saw, kept after the stream and its device are gone
struct PeriodRecord
{
  std::atomic<unsigned long> period_frames{0};
  std::atomic<unsigned long> buffer_frames{0};
  std::atomic<std::size_t> written{0};
};

// A playback device that records the period and buffer asked for, optionally grants a different
// buffer, and counts the samples written to it
class PeriodRecordingProxy : public IAudioDeviceProxy
{
public:
  PeriodRecordingProxy(std::shared_ptr<PeriodRecord> record, unsigned long granted_buffer)
  : record_(std::move(record)), granted_buffer_(granted_buffer) {}

  std::optional<std::string> open(DeviceParams & params, AudioDirection) override
  {
    record_->period_frames = params.period_frames;
    record_->buffer_frames = params.buffer_frames;
    if (granted_buffer_ != 0) {
      params.buffer_frames = granted_buffer_;
    }
    params.format = SampleFormat::Float;
    return std::nullopt;
  }
  void close() override {}
  int write(int samples, void *, int, const std::atomic<bool> *) override
  {
    record_->written += static_cast<std::size_t>(samples);
    return samples;
  }
  int read(int, void *, int, const std::atomic<bool> *) override {return -1;}
  bool is_open() const override {return true;}
  std::string device_name() const override {return "period";}
  std::string get_error() const override {return "";}
  SampleFormat get_format() const override {return SampleFormat::Float;}

private:
  std::shared_ptr<PeriodRecord> record_;
  unsigned long granted_buffer_;
};

// Opens a mono sink at samplerate with the given period settings on a PeriodRecordingProxy,
// plays nothing, waits for the stream to finish, and returns what the device saw
std::shared_ptr<PeriodRecord> play_empty_stream(
  int samplerate, double period_ms, int buffer_periods, unsigned long granted_buffer = 0)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto record = std::make_shared<PeriodRecord>();
  auto sink = std::make_unique<DeviceSink>("period",
      std::make_unique<PeriodRecordingProxy>(record, granted_buffer));
  sink->config_ranges_->samplerate_values = {samplerate};
  sink->config_ranges_->channel_values = {1};
  sink->period_ms_ = period_ms;
  sink->buffer_periods_ = buffer_periods;
  AudioStream stream(nullptr, std::move(sink), "period sink", 480);
  EXPECT_FALSE(stream.fix_parms().has_value());
  StreamShutdownGuard guard{&stream};
  EXPECT_FALSE(stream.start().has_value());
  stream.end_stream();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!stream.finished() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(stream.finished());
  return record;
}

/**
 * Test that a period of 0 ms asks the device for DEVICE_PERIOD_SIZE frames and that many
 * periods of buffer, whatever the sample rate.
 */
TEST(DevicePeriod, DefaultIsFramesAtAnyRate)
{
  auto record = play_empty_stream(16000, 0.0, DEVICE_BUFFER_PERIODS);
  EXPECT_EQ(record->period_frames.load(), static_cast<unsigned long>(DEVICE_PERIOD_SIZE));
  EXPECT_EQ(record->buffer_frames.load(), DEVICE_BUFFER_SIZE);
}

/**
 * Test that a period in milliseconds is converted at the stream's sample rate, and the buffer
 * is that many periods.
 */
TEST(DevicePeriod, MillisecondsConvertedAtTheStreamRate)
{
  auto record = play_empty_stream(16000, 10.0, 3);
  EXPECT_EQ(record->period_frames.load(), 160u);
  EXPECT_EQ(record->buffer_frames.load(), 480u);
}

/**
 * Test that the default period is DEVICE_PERIOD_MS, a whole number of frames at 44.1 kHz (and the
 * other usual rates), so that ALSA's plug converts rates exactly.
 */
TEST(DevicePeriod, DefaultIsTwentyMilliseconds)
{
  DeviceSink sink("period", std::make_unique<PeriodRecordingProxy>(
      std::make_shared<PeriodRecord>(), 0));
  EXPECT_DOUBLE_EQ(sink.period_ms_, DEVICE_PERIOD_MS);
  auto record = play_empty_stream(44100, DEVICE_PERIOD_MS, DEVICE_BUFFER_PERIODS);
  EXPECT_EQ(record->period_frames.load(), 882u);
  EXPECT_EQ(record->buffer_frames.load(), 882u * DEVICE_BUFFER_PERIODS);
}

/**
 * Test that a sink ending its stream fills the buffer the device granted with silence, not the
 * buffer it asked for, so that the end of the audio is played out.
 */
TEST(DevicePeriod, SilenceFillsTheGrantedBuffer)
{
  constexpr unsigned long GRANTED = 6000;  // more than DEVICE_BUFFER_SIZE
  auto record = play_empty_stream(16000, 0.0, DEVICE_BUFFER_PERIODS, GRANTED);
  EXPECT_GE(record->written.load(), GRANTED);
}
