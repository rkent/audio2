// Tests of the built-in text-to-speech engines (espeak, piper, templates) and their helpers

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

using audio2_stream::EspeakEngine;
using audio2_stream::PiperEngine;
using audio2_stream::TtsAudioFormat;
using audio2_stream::TtsEngineRegistry;
using audio2_stream::TtsParams;
using audio2_stream::TtsSampleFormat;
using audio2_stream::WavStreamParser;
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
// be skipped, with its padding byte) and data_size in place of the true audio size if set
std::vector<uint8_t> make_wav(
  const std::vector<int16_t> & samples, int samplerate, int channels,
  std::optional<uint32_t> data_size = std::nullopt)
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
  put32(wav, data_size.value_or(static_cast<uint32_t>(samples.size() * 2)));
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

TEST(WavStreamParser, ParsesByteByByte)
{
  auto samples = ramp(1001 * 2);
  auto wav = make_wav(samples, 22050, 2);
  Collected got;
  WavStreamParser parser(got.on_format(), got.on_audio());
  for (uint8_t byte : wav) {
    ASSERT_TRUE(parser.feed(&byte, 1)) << *parser.error();
  }
  ASSERT_TRUE(got.format);
  EXPECT_EQ(got.format->samplerate, 22050);
  EXPECT_EQ(got.format->channels, 2);
  EXPECT_EQ(got.format->sample_format, TtsSampleFormat::S16);
  EXPECT_EQ(got.frames, 1001u);
  EXPECT_EQ(got.samples16(), samples);
}

TEST(WavStreamParser, ParsesInOddPieces)
{
  auto samples = ramp(5000);
  auto wav = make_wav(samples, 16000, 1);
  Collected got;
  WavStreamParser parser(got.on_format(), got.on_audio());
  std::size_t offset = 0;
  for (std::size_t piece = 1; offset < wav.size(); piece = piece * 3 + 1) {
    std::size_t size = std::min(piece, wav.size() - offset);
    ASSERT_TRUE(parser.feed(wav.data() + offset, size)) << *parser.error();
    offset += size;
  }
  EXPECT_EQ(got.samples16(), samples);
}

TEST(WavStreamParser, StopsAtTheDataSize)
{
  auto samples = ramp(100);
  auto wav = make_wav(samples, 16000, 1);
  // A chunk after the audio must not be played as audio
  put_id(wav, "LIST");
  put32(wav, 4);
  put32(wav, 0x12345678);
  Collected got;
  WavStreamParser parser(got.on_format(), got.on_audio());
  ASSERT_TRUE(parser.feed(wav.data(), wav.size()));
  EXPECT_EQ(got.samples16(), samples);
}

TEST(WavStreamParser, PlaceholderSizeMeansUntilTheEnd)
{
  // What espeak writes to a pipe, where it cannot know the length
  auto samples = ramp(300);
  auto wav = make_wav(samples, 22050, 1, 0x7ffff000);
  Collected got;
  WavStreamParser parser(got.on_format(), got.on_audio());
  ASSERT_TRUE(parser.feed(wav.data(), wav.size()));
  EXPECT_EQ(got.samples16(), samples);
}

TEST(WavStreamParser, RejectsOtherFiles)
{
  std::string text = "this is not a sound file at all";
  Collected got;
  WavStreamParser parser(got.on_format(), got.on_audio());
  EXPECT_FALSE(parser.feed(reinterpret_cast<const uint8_t *>(text.data()), text.size()));
  ASSERT_TRUE(parser.error());
  EXPECT_FALSE(got.format);
}

TEST(WavStreamParser, StopsWhenAudioRefused)
{
  auto wav = make_wav(ramp(1000), 16000, 1);
  int calls = 0;
  WavStreamParser parser([](const TtsAudioFormat &) {return true;},
    [&](const void *, std::size_t) {return ++calls < 2;});
  // Byte by byte, so audio arrives in many calls
  bool going = true;
  for (std::size_t i = 0; i < wav.size() && going; i++) {
    going = parser.feed(&wav[i], 1);
  }
  EXPECT_FALSE(going);
  EXPECT_EQ(calls, 2);
  EXPECT_FALSE(parser.error()) << "refusing audio is not an error";
}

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

TEST(EspeakEngine, MissingProgramReported)
{
  EspeakEngine espeak({"audio2_stream_no_such_espeak"});
  Collected got;
  std::atomic<bool> stop{false};
  auto error = espeak.synthesize({"hello", "", "", ""}, got.on_format(), got.on_audio(), stop);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("could be run"), std::string::npos) << *error;
}

TEST(EspeakEngine, SpeaksIfInstalled)
{
  EspeakEngine espeak;
  Collected got;
  std::atomic<bool> stop{false};
  auto error = espeak.synthesize({"hello from the test", "", "", ""}, got.on_format(),
      got.on_audio(), stop);
  if (error && error->find("could be run") != std::string::npos) {
    GTEST_SKIP() << "espeak is not installed";
  }
  EXPECT_EQ(error, std::nullopt) << *error;
  ASSERT_TRUE(got.format);
  EXPECT_EQ(got.format->samplerate, 22050);
  EXPECT_EQ(got.format->channels, 1);
  EXPECT_GT(got.frames, 22050u / 2) << "about a second of speech";
}

TEST(TtsEngineRegistry, BuiltinsAndTemplatesRegistered)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp::Node>("builtin_engines_test");
  TtsEngineRegistry registry(*node);
  auto espeak = registry.find("espeak");
  ASSERT_NE(espeak, nullptr);
  EXPECT_EQ(registry.find(""), espeak) << "no name means espeak";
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
