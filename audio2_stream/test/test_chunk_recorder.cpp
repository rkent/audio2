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

// Tests of ChunkRecorder and its helpers: recording streams of chunks to sound files

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "audio2_stream/ChunkRecorder.hpp"
#include "audio2_stream/buffer_file.hpp"
#include "audio2_stream/chunk_codec.hpp"
#include "audio2_stream/config.hpp"

// Chunks in raw float samples, which decode to exactly the samples encoded
const audio2_stream::ChunkEncoding F32_CHUNKS{
  audio2_stream_msgs::msg::StreamHeader::ENCODING_PCM_F32LE, 0};

namespace fs = std::filesystem;
using audio2_stream::ChunkRecorder;
using AudioChunk = audio2_stream_msgs::msg::AudioChunk;
using audio2_stream::ChunkEvent;
using Clock = ChunkRecorder::Clock;

namespace
{

constexpr int FRAMES = 480;

// A fresh, empty directory for one test, removed afterwards
class TempDir
{
public:
  TempDir()
  {
    std::random_device rd;
    path_ = fs::temp_directory_path() / ("chunk_recorder_test_" + std::to_string(rd()));
    fs::create_directories(path_);
  }
  ~TempDir()
  {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }
  std::string file(const std::string & name) const {return (path_ / name).string();}
  std::vector<std::string> files() const
  {
    std::vector<std::string> names;
    for (const auto & entry : fs::recursive_directory_iterator(path_)) {
      if (entry.is_regular_file()) {
        names.push_back(fs::relative(entry.path(), path_).generic_string());
      }
    }
    std::sort(names.begin(), names.end());
    return names;
  }

private:
  fs::path path_;
};

// Sample i of a test signal: a different value for every sample, so misplaced audio shows
float signal(std::size_t i)
{
  return 0.5f * static_cast<float>(std::sin(0.01 * static_cast<double>(i)));
}

// Chunk sequence of a stream, with frames frames of channels channels starting at signal sample
// first_sample
ChunkEvent make_chunk(
  uint8_t stream, uint32_t sequence, int samplerate = 48000, int channels = 2,
  std::size_t first_sample = 0, const std::string & description = "test stream")
{
  ChunkEvent chunk;
  chunk.stream_id.fill(0);
  chunk.stream_id[0] = stream;
  chunk.sequence = sequence;
  chunk.description = description;
  chunk.audio.samplerate = samplerate;
  chunk.audio.channels = channels;
  chunk.audio.samples.resize(static_cast<std::size_t>(FRAMES) * channels);
  for (std::size_t i = 0; i < chunk.audio.samples.size(); ++i) {
    chunk.audio.samples[i] = signal(first_sample + i);
  }
  return chunk;
}

ChunkEvent make_eos(uint8_t stream)
{
  ChunkEvent chunk;
  chunk.stream_id.fill(0);
  chunk.stream_id[0] = stream;
  chunk.end = true;
  return chunk;
}

struct FileContents
{
  int samplerate = 0;
  int channels = 0;
  std::vector<float> samples;
};

FileContents read_file(const std::string & path)
{
  FileContents out;
  SndfileHandle file(path);
  EXPECT_FALSE(file.error()) << path << ": " << file.strError();
  out.samplerate = file.samplerate();
  out.channels = file.channels();
  out.samples.resize(static_cast<std::size_t>(file.frames()) * file.channels());
  file.readf(out.samples.data(), file.frames());
  return out;
}

ChunkRecorder::Options options_for(const TempDir & dir, const std::string & pattern)
{
  ChunkRecorder::Options options;
  options.pattern = dir.file(pattern);
  return options;
}

}  // namespace

TEST(ChunkCodec, EncodeDecodeRoundTrip)
{
  const auto event = make_chunk(1, 1, 24000, 1);
  AudioChunk chunk;
  auto err = audio2_stream::encode_chunk_audio(event.audio.samples.data(), FRAMES, 1, 24000,
      F32_CHUNKS, chunk);
  ASSERT_FALSE(err.has_value()) << *err;
  audio2_stream::DecodedAudio audio;
  ASSERT_FALSE(audio2_stream::decode_chunk_audio(chunk, audio).has_value());
  EXPECT_EQ(audio.samplerate, 24000);
  EXPECT_EQ(audio.channels, 1);
  ASSERT_EQ(audio.frames(), static_cast<std::size_t>(FRAMES));
  for (std::size_t i = 0; i < audio.samples.size(); ++i) {
    EXPECT_EQ(audio.samples[i], signal(i));
  }
}

TEST(RecordPattern, ExpandsPlaceholders)
{
  audio2_stream::RecordPatternValues values{"20261206-101500", "mic", "0a1b2c3d", 1};
  EXPECT_EQ(audio2_stream::expand_record_pattern("rec/{time}_{description}_{uuid}.wav", values),
    "rec/20261206-101500_mic_0a1b2c3d.wav");
  values.n = 3;
  EXPECT_EQ(audio2_stream::expand_record_pattern("rec/{description}-{n}.flac", values),
    "rec/mic-3.flac");
  // Without {n}, numbers after the first go before the extension
  EXPECT_EQ(audio2_stream::expand_record_pattern("rec/{description}.wav", values),
    "rec/mic_3.wav");
}

TEST(RecordPattern, SanitizesDescriptions)
{
  EXPECT_EQ(audio2_stream::sanitize_for_file_name("Audio capture from plughw:CARD=PCH,DEV=0"),
    "Audio_capture_from_plughw_CARD_PCH_DEV_0");
  EXPECT_EQ(audio2_stream::sanitize_for_file_name("../../etc/passwd"), "etc_passwd");
  EXPECT_EQ(audio2_stream::sanitize_for_file_name("sounds/ding.wav"), "sounds_ding_wav");
  EXPECT_EQ(audio2_stream::sanitize_for_file_name("///"), "stream");
  EXPECT_EQ(audio2_stream::sanitize_for_file_name(std::string(200, 'a')).size(), 60u);
}

TEST(RecordPattern, FormatFromExtension)
{
  EXPECT_EQ(audio2_stream::record_format_for_path("a.wav"), SF_FORMAT_WAV | SF_FORMAT_FLOAT);
  EXPECT_EQ(audio2_stream::record_format_for_path("a.FLAC"), SF_FORMAT_FLAC | SF_FORMAT_PCM_16);
  EXPECT_EQ(audio2_stream::record_format_for_path("a.ogg"), SF_FORMAT_OGG | SF_FORMAT_VORBIS);
  EXPECT_EQ(audio2_stream::record_format_for_path("a.opus"), SF_FORMAT_OGG | SF_FORMAT_OPUS);
  EXPECT_EQ(audio2_stream::record_format_for_path("a.mp3"),
    SNDFILE_FORMAT_MPEG | SNDFILE_FORMAT_MPEG_LAYER_III);
  EXPECT_FALSE(audio2_stream::record_format_for_path("a.aac").has_value());
  EXPECT_THROW(ChunkRecorder(ChunkRecorder::Options{"a.aac", 0.0, 2.0}), std::invalid_argument);
}

TEST(ChunkRecorder, RecordsStreamToWav)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "{description}.wav"));
  std::vector<ChunkRecorder::FileEvent> closed;
  recorder.on_closed = [&closed](const ChunkRecorder::FileEvent & e) {closed.push_back(e);};
  const auto now = Clock::now();
  for (uint32_t seq = 1; seq <= 5; ++seq) {
    auto problem = recorder.feed(make_chunk(1, seq, 48000, 2, (seq - 1) * FRAMES * 2), now);
    EXPECT_FALSE(problem.has_value()) << *problem;
  }
  EXPECT_EQ(recorder.open_files(), 1u);
  recorder.feed(make_eos(1), now);
  EXPECT_EQ(recorder.open_files(), 0u);
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].frames, 5 * FRAMES);
  EXPECT_EQ(dir.files(), (std::vector<std::string>{"test_stream.wav"}));

  auto contents = read_file(dir.file("test_stream.wav"));
  EXPECT_EQ(contents.samplerate, 48000);
  EXPECT_EQ(contents.channels, 2);
  ASSERT_EQ(contents.samples.size(), static_cast<std::size_t>(5 * FRAMES * 2));
  for (std::size_t i = 0; i < contents.samples.size(); ++i) {
    ASSERT_EQ(contents.samples[i], signal(i)) << "sample " << i;
  }
}

TEST(ChunkRecorder, FileIsReadableBeforeClose)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "open.wav"));
  const auto now = Clock::now();
  recorder.feed(make_chunk(1, 1), now);
  recorder.feed(make_chunk(1, 2), now);
  SndfileHandle file(dir.file("open.wav"));
  EXPECT_EQ(file.frames(), 2 * FRAMES);
}

TEST(ChunkRecorder, FillsLostChunksWithSilence)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "gap.wav"));
  const auto now = Clock::now();
  EXPECT_FALSE(recorder.feed(make_chunk(1, 1, 16000, 1, 0), now).has_value());
  EXPECT_FALSE(recorder.feed(make_chunk(1, 2, 16000, 1, FRAMES), now).has_value());
  // Chunk 3 is lost
  auto problem = recorder.feed(make_chunk(1, 4, 16000, 1, 3 * FRAMES), now);
  ASSERT_TRUE(problem.has_value());
  EXPECT_NE(problem->find("lost"), std::string::npos) << *problem;
  recorder.stop();

  auto contents = read_file(dir.file("gap.wav"));
  ASSERT_EQ(contents.samples.size(), static_cast<std::size_t>(4 * FRAMES));
  for (std::size_t i = 0; i < contents.samples.size(); ++i) {
    const bool lost = i >= 2 * FRAMES && i < 3 * FRAMES;
    ASSERT_EQ(contents.samples[i], lost ? 0.0f : signal(i)) << "sample " << i;
  }
}

TEST(ChunkRecorder, SkipsRepeatedChunks)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "dup.wav"));
  const auto now = Clock::now();
  recorder.feed(make_chunk(1, 1), now);
  recorder.feed(make_chunk(1, 2), now);
  EXPECT_TRUE(recorder.feed(make_chunk(1, 2), now).has_value());
  recorder.stop();
  EXPECT_EQ(read_file(dir.file("dup.wav")).samples.size(),
    static_cast<std::size_t>(2 * FRAMES * 2));
}

TEST(ChunkRecorder, ClosesIdleStreams)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "idle.wav"));
  int closed = 0;
  recorder.on_closed = [&closed](const ChunkRecorder::FileEvent &) {++closed;};
  const auto t0 = Clock::now();
  recorder.feed(make_chunk(1, 1), t0);
  recorder.close_idle(t0 + std::chrono::seconds(1));
  EXPECT_EQ(recorder.open_files(), 1u);
  recorder.close_idle(t0 + std::chrono::seconds(3));
  EXPECT_EQ(recorder.open_files(), 0u);
  EXPECT_EQ(closed, 1);
}

TEST(ChunkRecorder, SeparatesStreamsAndAvoidsOverwriting)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "rec/{description}.wav"));
  const auto now = Clock::now();
  // Two streams with the same description at once
  recorder.feed(make_chunk(1, 1), now);
  recorder.feed(make_chunk(2, 1), now);
  recorder.feed(make_chunk(2, 2), now);
  recorder.stop();
  EXPECT_EQ(dir.files(), (std::vector<std::string>{"rec/test_stream.wav",
      "rec/test_stream_2.wav"}));
  EXPECT_EQ(read_file(dir.file("rec/test_stream.wav")).samples.size(),
    static_cast<std::size_t>(FRAMES * 2));
  EXPECT_EQ(read_file(dir.file("rec/test_stream_2.wav")).samples.size(),
    static_cast<std::size_t>(2 * FRAMES * 2));
  // A later recording does not overwrite either
  ChunkRecorder again(options_for(dir, "rec/{description}.wav"));
  again.feed(make_chunk(3, 1), now);
  again.stop();
  EXPECT_EQ(dir.files().size(), 3u);
}

TEST(ChunkRecorder, FormatChangeStartsNewFile)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "fmt.wav"));
  const auto now = Clock::now();
  recorder.feed(make_chunk(1, 1, 48000, 2), now);
  recorder.feed(make_chunk(1, 2, 16000, 1), now);
  recorder.stop();
  EXPECT_EQ(dir.files(), (std::vector<std::string>{"fmt.wav", "fmt_2.wav"}));
  EXPECT_EQ(read_file(dir.file("fmt.wav")).samplerate, 48000);
  auto second = read_file(dir.file("fmt_2.wav"));
  EXPECT_EQ(second.samplerate, 16000);
  EXPECT_EQ(second.channels, 1);
}

TEST(ChunkRecorder, SplitsAtSplitSeconds)
{
  TempDir dir;
  auto options = options_for(dir, "part-{n}.wav");
  options.split_seconds = 0.025;  // 1200 frames at 48000 Hz
  ChunkRecorder recorder(options);
  const auto now = Clock::now();
  for (uint32_t seq = 1; seq <= 5; ++seq) {  // 2400 frames
    recorder.feed(make_chunk(1, seq, 48000, 1, (seq - 1) * FRAMES), now);
  }
  recorder.stop();
  EXPECT_EQ(dir.files(), (std::vector<std::string>{"part-1.wav", "part-2.wav"}));
  auto first = read_file(dir.file("part-1.wav"));
  auto second = read_file(dir.file("part-2.wav"));
  ASSERT_EQ(first.samples.size(), 1200u);
  ASSERT_EQ(second.samples.size(), 1200u);
  // The split loses nothing
  EXPECT_EQ(second.samples[0], signal(1200));
}

TEST(ChunkRecorder, WritesCompressedFormats)
{
  TempDir dir;
  const auto now = Clock::now();
  for (const std::string name : {"a.flac", "a.ogg", "a.opus", "a.mp3"}) {
    SF_INFO info{};
    info.samplerate = 48000;
    info.channels = 1;
    info.format = *audio2_stream::record_format_for_path(name);
    if (!sf_format_check(&info)) {
      // MP3 needs libsndfile 1.1.0 or later (Ubuntu 22.04 has 1.0.31)
      std::cout << "libsndfile cannot write " << name << ", skipped\n";
      continue;
    }
    ChunkRecorder recorder(options_for(dir, name));
    for (uint32_t seq = 1; seq <= 10; ++seq) {
      recorder.feed(make_chunk(1, seq, 48000, 1, (seq - 1) * FRAMES), now);
    }
    recorder.stop();
    auto contents = read_file(dir.file(name));
    EXPECT_EQ(contents.samplerate, 48000) << name;
    EXPECT_EQ(contents.samples.size(), static_cast<std::size_t>(10 * FRAMES)) << name;
    if (name == "a.flac") {
      // 16 bit
      for (std::size_t i = 0; i < contents.samples.size(); ++i) {
        ASSERT_NEAR(contents.samples[i], signal(i), 1e-4) << "sample " << i;
      }
    }
  }
}

TEST(ChunkRecorder, OpusRefusesOtherRates)
{
  TempDir dir;
  ChunkRecorder recorder(options_for(dir, "a.opus"));
  auto error = recorder.feed(make_chunk(1, 1, 44100, 1, 0), Clock::now());
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("44100 Hz"), std::string::npos) << *error;
  recorder.stop();
  EXPECT_TRUE(dir.files().empty());
}

TEST(ChunkRecorder, StopsAtMaxSecondsOverAllFiles)
{
  TempDir dir;
  auto options = options_for(dir, "part-{n}.wav");
  options.split_seconds = 0.0125;  // 600 frames at 48000 Hz
  options.max_seconds = 0.025;     // 1200 frames: two files
  ChunkRecorder recorder(options);
  std::vector<ChunkRecorder::FileEvent> closed;
  recorder.on_closed = [&closed](const ChunkRecorder::FileEvent & event) {
      closed.push_back(event);
    };
  const auto now = Clock::now();
  for (uint32_t seq = 1; seq <= 5; ++seq) {  // 2400 frames
    EXPECT_FALSE(recorder.feed(make_chunk(1, seq, 48000, 1, (seq - 1) * FRAMES), now));
  }
  // The rest of the stream, even in a new format, is ignored, and its end is quiet
  EXPECT_FALSE(recorder.feed(make_chunk(1, 6, 16000, 1), now));
  recorder.feed(make_eos(1), now);
  // A new stream is recorded from the start
  recorder.feed(make_chunk(2, 1, 48000, 1), now);
  recorder.stop();

  ASSERT_EQ(closed.size(), 3u);
  EXPECT_FALSE(closed[0].reached_max);
  EXPECT_TRUE(closed[1].reached_max);
  EXPECT_FALSE(closed[2].reached_max);
  EXPECT_EQ(read_file(dir.file("part-1.wav")).samples.size(), 600u);
  auto second = read_file(dir.file("part-2.wav"));
  ASSERT_EQ(second.samples.size(), 600u);
  EXPECT_EQ(second.samples[0], signal(600));
  EXPECT_EQ(dir.files().size(), 3u);
}
