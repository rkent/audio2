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

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

#include "audio2_stream/CoreAudioProxyImpl.hpp"

/**
 * Unit tests for the Core Audio backend. Tests that need an audio device
 * are skipped on machines without one.
 */

#define REQUIRE_DEVICE(direction) \
  if (CoreAudioProxyImpl::list_device_names(direction).empty()) { \
    GTEST_SKIP() << "No Core Audio device for this direction"; \
  }

TEST(CoreAudioFormatTest, SupportedFormats)
{
  auto f32 = coreaudio_sample_format(SampleFormat::Float);
  ASSERT_TRUE(f32.has_value());
  EXPECT_TRUE(f32->is_float);
  EXPECT_EQ(f32->container_bits, 32);
  EXPECT_EQ(f32->valid_bits, 32);

  auto f64 = coreaudio_sample_format(SampleFormat::Float64);
  ASSERT_TRUE(f64.has_value());
  EXPECT_TRUE(f64->is_float);
  EXPECT_EQ(f64->container_bits, 64);

  auto s16 = coreaudio_sample_format(SampleFormat::S16);
  ASSERT_TRUE(s16.has_value());
  EXPECT_FALSE(s16->is_float);
  EXPECT_EQ(s16->container_bits, 16);
  EXPECT_EQ(s16->valid_bits, 16);

  auto s32 = coreaudio_sample_format(SampleFormat::S32);
  ASSERT_TRUE(s32.has_value());
  EXPECT_FALSE(s32->is_float);
  EXPECT_EQ(s32->container_bits, 32);

  // ALSA S24 is 24 significant bits in a 32-bit container
  auto s24 = coreaudio_sample_format(SampleFormat::S24);
  ASSERT_TRUE(s24.has_value());
  EXPECT_FALSE(s24->is_float);
  EXPECT_EQ(s24->container_bits, 32);
  EXPECT_EQ(s24->valid_bits, 24);
}

TEST(CoreAudioFormatTest, UnsupportedFormats)
{
  EXPECT_FALSE(coreaudio_sample_format(SampleFormat::U8).has_value());
  EXPECT_FALSE(coreaudio_sample_format(SampleFormat::Unknown).has_value());
}

TEST(CoreAudioProxyTest, UnknownDeviceListsAvailable)
{
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = "nonexistent_audio_device_12345";
  params.channels = 2;
  params.samplerate = 48000;
  auto result = proxy.open(params, AudioDirection::Playback);
  ASSERT_TRUE(result.has_value());
  EXPECT_NE(result->find("not found"), std::string::npos) << *result;
  EXPECT_NE(result->find("Available playback devices"), std::string::npos) << *result;
  EXPECT_FALSE(proxy.is_open());
}

TEST(CoreAudioProxyTest, DeviceByName)
{
  REQUIRE_DEVICE(AudioDirection::Playback);
  auto names = CoreAudioProxyImpl::list_device_names(AudioDirection::Playback);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = names.front();
  params.channels = 2;
  params.samplerate = 48000;
  auto result = proxy.open(params, AudioDirection::Playback);
  EXPECT_FALSE(result.has_value()) << *result;
  EXPECT_EQ(proxy.device_name(), names.front());
}

TEST(CoreAudioProxyTest, PlaybackSilence)
{
  REQUIRE_DEVICE(AudioDirection::Playback);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = "default";
  params.channels = 1;
  params.samplerate = 24000;  // Not a typical device rate, so this exercises conversion
  params.format = SampleFormat::Float;
  auto result = proxy.open(params, AudioDirection::Playback);
  ASSERT_FALSE(result.has_value()) << *result;
  EXPECT_TRUE(proxy.is_open());
  EXPECT_EQ(params.samplerate, 24000u);
  EXPECT_EQ(proxy.get_format(), SampleFormat::Float);
  EXPECT_EQ(proxy.device_name(), "default");

  // 500 ms of silence, more than the buffer, so write() has to wait for playback
  std::vector<float> silence(12000, 0.0f);
  int written = proxy.write(static_cast<int>(silence.size()), silence.data(), 1);
  EXPECT_EQ(written, static_cast<int>(silence.size())) << proxy.get_error();

  proxy.close();
  EXPECT_FALSE(proxy.is_open());
}

TEST(CoreAudioProxyTest, CloseDrainsPlayback)
{
  REQUIRE_DEVICE(AudioDirection::Playback);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = "default";
  params.channels = 2;
  params.samplerate = 48000;
  params.format = SampleFormat::S16;
  auto result = proxy.open(params, AudioDirection::Playback);
  ASSERT_FALSE(result.has_value()) << *result;

  // 50 ms, less than the start threshold, so only close() starts playback
  std::vector<int16_t> silence(2400 * 2, 0);
  EXPECT_EQ(proxy.write(static_cast<int>(silence.size()), silence.data(), 2),
    static_cast<int>(silence.size()));
  auto start = std::chrono::steady_clock::now();
  proxy.close();
  auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, std::chrono::milliseconds(40));
  EXPECT_LT(elapsed, std::chrono::seconds(2));
}

TEST(CoreAudioProxyTest, WriteKeepsPaceWithPlayback)
{
  REQUIRE_DEVICE(AudioDirection::Playback);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = "default";
  params.channels = 1;
  params.samplerate = 48000;
  params.format = SampleFormat::Float;
  auto result = proxy.open(params, AudioDirection::Playback);
  ASSERT_FALSE(result.has_value()) << *result;

  // 1 s of silence in 10 ms writes. Once the buffer is full, each write waits for the callbacks
  // to make room; if they did not wake it, it would wait out its full poll interval each time
  // and fall far behind real time.
  std::vector<float> chunk(480, 0.0f);
  auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 100; ++i) {
    ASSERT_EQ(proxy.write(static_cast<int>(chunk.size()), chunk.data(), 1),
      static_cast<int>(chunk.size())) << proxy.get_error();
  }
  auto elapsed = std::chrono::steady_clock::now() - start;
  // About 1 s: less by what the buffers hold, more by the queue's start-up (1.13 s on an
  // Intel Mac mini, with and without the lock-free rework)
  EXPECT_GE(elapsed, std::chrono::milliseconds(600));
  EXPECT_LT(elapsed, std::chrono::milliseconds(1600));
  proxy.close();
}

TEST(CoreAudioProxyTest, AllFormatsOpen)
{
  REQUIRE_DEVICE(AudioDirection::Playback);
  for (SampleFormat format : {SampleFormat::Float, SampleFormat::Float64, SampleFormat::S16,
      SampleFormat::S24, SampleFormat::S32})
  {
    CoreAudioProxyImpl proxy;
    DeviceParams params;
    params.channels = 2;
    params.samplerate = 44100;
    params.format = format;
    auto result = proxy.open(params, AudioDirection::Playback);
    ASSERT_FALSE(result.has_value()) << *result;
    EXPECT_EQ(proxy.get_format(), format) << "format " << static_cast<int>(format);
    std::vector<uint8_t> silence(4410 * 2 * sample_format_bytes(format), 0);
    EXPECT_EQ(proxy.write(4410 * 2, silence.data(), 2), 4410 * 2) << proxy.get_error();
    proxy.close();
  }
}

TEST(CoreAudioProxyTest, PreopenThenOpen)
{
  REQUIRE_DEVICE(AudioDirection::Playback);
  CoreAudioProxyImpl proxy;
  auto preopen_result = proxy.preopen("default", AudioDirection::Playback);
  ASSERT_FALSE(preopen_result.has_value()) << *preopen_result;
  EXPECT_TRUE(proxy.is_open());
  EXPECT_EQ(proxy.device_name(), "default");

  DeviceParams params;
  params.device = "default";
  params.channels = 2;
  params.samplerate = 48000;
  auto result = proxy.open(params, AudioDirection::Playback);
  EXPECT_FALSE(result.has_value()) << *result;
}

TEST(CoreAudioProxyTest, CaptureSamples)
{
  REQUIRE_DEVICE(AudioDirection::Capture);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = "default";
  params.channels = 2;
  params.samplerate = 48000;
  params.format = SampleFormat::Float;
  auto result = proxy.open(params, AudioDirection::Capture);
  ASSERT_FALSE(result.has_value()) << *result;

  // 100 ms of stereo audio, read in two parts to exercise leftover buffer handling
  std::vector<float> buffer(4800 * 2, 1.0f);
  ASSERT_EQ(proxy.get_format(), SampleFormat::Float);  // the buffer holds floats
  int first = proxy.read(1001 * 2, buffer.data(), 2);
  EXPECT_EQ(first, 1001 * 2) << proxy.get_error();
  int second = proxy.read(3799 * 2, buffer.data() + first, 2);
  EXPECT_EQ(second, 3799 * 2) << proxy.get_error();

  proxy.close();
}

TEST(CoreAudioProxyTest, CaptureAtLowRate)
{
  REQUIRE_DEVICE(AudioDirection::Capture);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.channels = 1;
  params.samplerate = 16000;  // Typical for speech, and rarely a device's own rate
  params.format = SampleFormat::S16;
  auto result = proxy.open(params, AudioDirection::Capture);
  ASSERT_FALSE(result.has_value()) << *result;

  // 200 ms should take about that long to arrive
  std::vector<int16_t> buffer(3200, 0);
  auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(proxy.read(static_cast<int>(buffer.size()), buffer.data(), 1), 3200) <<
    proxy.get_error();
  auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, std::chrono::milliseconds(100));
  EXPECT_LT(elapsed, std::chrono::seconds(2));
}

TEST(CoreAudioProxyTest, CaptureDropsBacklogWhenReadFallsBehind)
{
  REQUIRE_DEVICE(AudioDirection::Capture);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = "default";
  params.channels = 1;
  params.samplerate = 16000;
  params.format = SampleFormat::Float;
  auto result = proxy.open(params, AudioDirection::Capture);
  ASSERT_FALSE(result.has_value()) << *result;

  // Not reading for longer than the proxy keeps captured audio (1 s) overruns it. The next
  // read() drops the backlog, so its audio is new, and takes about as long as it lasts to come.
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  std::vector<float> buffer(1600, 0.0f);  // 100 ms
  auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(proxy.read(static_cast<int>(buffer.size()), buffer.data(), 1), 1600) <<
    proxy.get_error();
  auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, std::chrono::milliseconds(50));
  EXPECT_LT(elapsed, std::chrono::seconds(2));
  proxy.close();
}

TEST(CoreAudioProxyTest, ReadStopsOnShutdownFlag)
{
  REQUIRE_DEVICE(AudioDirection::Capture);
  CoreAudioProxyImpl proxy;
  DeviceParams params;
  params.device = "default";
  params.channels = 1;
  params.samplerate = 16000;
  auto result = proxy.open(params, AudioDirection::Capture);
  ASSERT_FALSE(result.has_value()) << *result;

  std::atomic<bool> shutdown_flag{true};
  std::vector<float> buffer(16000, 0.0f);
  int got = proxy.read(static_cast<int>(buffer.size()), buffer.data(), 1, &shutdown_flag);
  EXPECT_EQ(got, 0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
