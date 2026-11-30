// Tests of the built-in text-to-speech engines (piper, templates) and their helpers

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "audio2_stream/TtsEngineRegistry.hpp"
#include "BuiltinTtsEngines.hpp"

using audio2_stream::PiperEngine;
using audio2_stream::TtsAudioFormat;
using audio2_stream::TtsEngineRegistry;
using audio2_stream::TtsParams;
using audio2_stream::TtsSampleFormat;
using namespace std::chrono_literals;

namespace
{

void put16(std::vector<uint8_t> & out, uint16_t value)
{
  out.push_back(value & 0xff);
  out.push_back(value >> 8);
}

void put32(std::vector<uint8_t> & out, uint32_t value)
{
  for (int i = 0; i < 4; i++) {
    out.push_back((value >> (8 * i)) & 0xff);
  }
}

void put_id(std::vector<uint8_t> & out, const char * id)
{
  out.insert(out.end(), id, id + 4);
}

// A WAV file of the given 16-bit samples, with an odd-sized chunk before the audio (which must
// be skipped, with its padding byte)
std::vector<uint8_t> make_wav(const std::vector<int16_t> & samples, int samplerate, int channels)
{
  std::vector<uint8_t> wav;
  put_id(wav, "RIFF");
  put32(wav, 0);  // Size, unused
  put_id(wav, "WAVE");
  put_id(wav, "LIST");
  put32(wav, 3);
  wav.insert(wav.end(), {'a', 'b', 'c', 0});  // 3 bytes and a padding byte
  put_id(wav, "fmt ");
  put32(wav, 16);
  put16(wav, 1);  // PCM
  put16(wav, channels);
  put32(wav, samplerate);
  put32(wav, samplerate * channels * 2);
  put16(wav, channels * 2);
  put16(wav, 16);
  put_id(wav, "data");
  put32(wav, static_cast<uint32_t>(samples.size() * 2));
  for (int16_t sample : samples) {
    put16(wav, static_cast<uint16_t>(sample));
  }
  return wav;
}

std::vector<int16_t> ramp(std::size_t count)
{
  std::vector<int16_t> values(count);
  for (std::size_t i = 0; i < count; i++) {
    values[i] = static_cast<int16_t>(i * 13 - 5000);
  }
  return values;
}

// Collects what a parser or engine delivers
struct Collected
{
  std::optional<TtsAudioFormat> format;
  std::vector<uint8_t> bytes;
  std::size_t frames = 0;
  std::size_t frame_bytes = 0;

  audio2_stream::TtsEngine::FormatCallback on_format()
  {
    return [this](const TtsAudioFormat & f) {
             format = f;
             frame_bytes = f.channels * (f.sample_format == TtsSampleFormat::S16 ? 2 : 4);
             return true;
           };
  }

  audio2_stream::TtsEngine::AudioCallback on_audio()
  {
    return [this](const void * data, std::size_t count) {
             auto * p = static_cast<const uint8_t *>(data);
             bytes.insert(bytes.end(), p, p + count * frame_bytes);
             frames += count;
             return true;
           };
  }

  std::vector<int16_t> samples16() const
  {
    std::vector<int16_t> samples(bytes.size() / 2);
    std::memcpy(samples.data(), bytes.data(), samples.size() * 2);
    return samples;
  }
};

}  // namespace

TEST(DecodeSoundFile, DecodesToFloat)
{
  auto wav = make_wav(ramp(2000), 24000, 2);
  Collected got;
  std::atomic<bool> stop{false};
  auto error = audio2_stream::decode_sound_file(wav, got.on_format(), got.on_audio(), stop);
  EXPECT_EQ(error, std::nullopt) << *error;
  ASSERT_TRUE(got.format);
  EXPECT_EQ(got.format->samplerate, 24000);
  EXPECT_EQ(got.format->channels, 2);
  EXPECT_EQ(got.format->sample_format, TtsSampleFormat::F32);
  EXPECT_EQ(got.frames, 1000u);
}

namespace
{

// A stand-in for piper: checks its arguments and the text on stdin, then writes 16-bit audio
// in two writes that split a sample, followed by a stray odd byte
const char * FAKE_PIPER =
  R"(
import sys, time
args = sys.argv[1:]
text = sys.stdin.read()
if args[:2] != ['--output-raw', '-m'] or text != 'hello piper':
    sys.exit(3)
if args[2] == 'sleepy-voice':
    time.sleep(30)
out = sys.stdout.buffer
data = b'\x01\x00' * 1001
out.write(data[:777]); out.flush()
time.sleep(0.05)
out.write(data[777:] + b'\x07'); out.flush()
)";

std::unique_ptr<PiperEngine> fake_piper()
{
  return std::make_unique<PiperEngine>(std::vector<std::string>{PYTHON_EXECUTABLE, "-c",
             FAKE_PIPER});
}

}  // namespace

TEST(PiperEngine, StreamsRawAudio)
{
  auto piper = fake_piper();
  Collected got;
  std::atomic<bool> stop{false};
  auto error = piper->synthesize({"hello piper", "", "", ""}, got.on_format(), got.on_audio(),
      stop);
  EXPECT_EQ(error, std::nullopt) << *error;
  ASSERT_TRUE(got.format);
  EXPECT_EQ(got.format->samplerate, 22050) << "the default voice is medium quality";
  EXPECT_EQ(got.format->channels, 1);
  EXPECT_EQ(got.frames, 1001u) << "whole samples only, across the split";
  EXPECT_EQ(got.samples16(), std::vector<int16_t>(1001, 1));
}

TEST(PiperEngine, LowVoicesAre16000Hz)
{
  EXPECT_EQ(PiperEngine::samplerate_for_voice("en_US-amy-low"), 16000);
  EXPECT_EQ(PiperEngine::samplerate_for_voice("en_US-amy-medium"), 22050);
  EXPECT_EQ(PiperEngine::samplerate_for_voice(""), 22050);
}

TEST(PiperEngine, FailureReported)
{
  auto piper = fake_piper();
  Collected got;
  std::atomic<bool> stop{false};
  // Wrong text, so the fake exits with code 3
  auto error = piper->synthesize({"other text", "", "", ""}, got.on_format(), got.on_audio(),
      stop);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("code 3"), std::string::npos) << *error;
}

TEST(PiperEngine, OptionLikeVoiceRejected)
{
  auto piper = fake_piper();
  Collected got;
  std::atomic<bool> stop{false};
  auto error = piper->synthesize({"hello piper", "--help", "", ""}, got.on_format(),
      got.on_audio(), stop);
  ASSERT_TRUE(error);
  EXPECT_FALSE(got.format);
}

TEST(PiperEngine, StopEndsTheProgram)
{
  auto piper = fake_piper();
  Collected got;
  std::atomic<bool> stop{false};
  std::thread stopper([&] {
      std::this_thread::sleep_for(200ms);
      stop.store(true);
      piper->wake();
    });
  auto start = std::chrono::steady_clock::now();
  auto error = piper->synthesize({"hello piper", "sleepy-voice", "", ""}, got.on_format(),
      got.on_audio(), stop);
  stopper.join();
  EXPECT_EQ(error, std::nullopt) << *error;
  EXPECT_LT(std::chrono::steady_clock::now() - start, 5s);
  EXPECT_EQ(got.frames, 0u);
}

TEST(TtsEngineRegistry, BuiltinsAndTemplatesRegistered)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("builtin_engines_test");
  TtsEngineRegistry registry(*node);
  // espeak is a worker, registered only if espeak_tts_worker is installed
  EXPECT_EQ(registry.find(""), registry.find("espeak")) << "no name means espeak";
  EXPECT_NE(registry.find("piper"), nullptr);
  EXPECT_NE(registry.find("tiny-tts-http"), nullptr) << "installed template";
  EXPECT_NE(registry.find("tone"), nullptr) << "plugins are still found";
  EXPECT_EQ(registry.find("no-such-provider"), nullptr);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
