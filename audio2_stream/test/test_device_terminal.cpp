#include <gtest/gtest.h>
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/IAudioDeviceProxy.hpp"
#ifdef _WIN32
#include "audio2_stream/WasapiProxyImpl.hpp"
#elif defined(__APPLE__)
#include "audio2_stream/CoreAudioProxyImpl.hpp"
#endif
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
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
    // TODO: need to set sink channel, samplerate, and format.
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
    stream->queue_.push(test_data);
    stream->data_available_.store(true);
    stream->data_available_.notify_one();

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
    EXPECT_GT(stream->queue_.read_available(),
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
  int write(int samples, void * data, int, std::atomic<bool> *) override
  {
    const float * values = static_cast<const float *>(data);
    std::lock_guard<std::mutex> lock(mutex_);
    written_->insert(written_->end(), values, values + samples);
    return samples;
  }
  int read(int, void *, int, std::atomic<bool> *) override {return 0;}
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
    std::vector<float> samples(static_cast<std::size_t>(chunk_frames) * stream->channels_,
      value);
    std::vector<uint8_t> chunk(samples.size() * sizeof(float));
    std::memcpy(chunk.data(), samples.data(), chunk.size());
    ASSERT_TRUE(stream->queue_.push(chunk));
    if (notify) {
      stream->data_available_.store(true);
      stream->data_available_.notify_one();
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
    for (std::size_t i = stream->channels_; i < written->size(); ++i) {
      step = std::max(step, std::fabs((*written)[i] - (*written)[i - stream->channels_]));
    }
    return step;
  }

  std::size_t fade_frames() const
  {
    return std::min(chunk_frames, stream->samplerate_ * FADE_OUT_MS / 1000);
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
  const std::size_t chunk_samples = f.chunk_frames * f.stream->channels_;
  f.wait_for_samples(chunk_samples);
  f.push(0.5f, false);  // Left queued: the stop wakes the sink
  f.stream->shutdown();

  const auto & w = *f.written;
  const std::size_t fade_samples = f.fade_frames() * f.stream->channels_;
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
  f.push(0.5f, false);
  ASSERT_TRUE(f.stream->queue_.push(std::vector<uint8_t>()));  // End of stream
  f.stream->data_available_.store(true);
  f.stream->data_available_.notify_one();
  const std::size_t chunk_samples = f.chunk_frames * f.stream->channels_;
  const std::size_t ramp_frames = f.stream->samplerate_ * FADE_OUT_MS / 1000;
  f.wait_for_samples(chunk_samples + ramp_frames * f.stream->channels_);
  f.stream->shutdown();

  const auto & w = *f.written;
  EXPECT_FLOAT_EQ(w[chunk_samples], 0.5f * (1.0f - 1.0f / ramp_frames));
  EXPECT_FLOAT_EQ(w[chunk_samples + ramp_frames * f.stream->channels_ - 1], 0.0f);
  EXPECT_LE(f.max_step(), 0.5f / ramp_frames + 1e-6f);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
