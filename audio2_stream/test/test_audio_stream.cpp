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
#include <cstdlib>
#include <memory>
#include <new>
#include <vector>
#include <thread>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/buffer_file.hpp"

// The chunk encoding the nodes publish by default
const audio2_stream::ChunkEncoding DEFAULT_CHUNKS{};

// Count the allocations a thread makes while counting is on: the replacement operator new below
// serves the whole program, but counts only on a thread that has set allocation_counting.

namespace
{
thread_local bool allocation_counting = false;
thread_local std::size_t allocation_count = 0;
}  // namespace

void * operator new(std::size_t size)
{
  if (allocation_counting) {
    ++allocation_count;
  }
  if (void * p = std::malloc(size == 0 ? 1 : size)) {
    return p;
  }
  throw std::bad_alloc();
}

void operator delete(void * p) noexcept
{
  std::free(p);
}

void operator delete(void * p, std::size_t) noexcept
{
  std::free(p);
}

/**
 * Test fixture for AudioStream unit tests.
 */
class AudioStreamTest : public ::testing::Test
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
        // Clean up any test files
    std::remove(test_audio_file_.c_str());
  }

    // Helper to create a simple test audio file
  void createTestAudioFile(const std::string & filename, int samplerate = 48000, int channels = 2)
  {
    SndfileHandle file(filename.c_str(), SFM_WRITE, SF_FORMAT_WAV | SF_FORMAT_PCM_16, channels,
      samplerate);

        // Write 1 second of sine wave test audio
    std::vector<short> samples(samplerate * channels);
    for (int i = 0; i < samplerate; i++) {
      short value = static_cast<short>(32767 * 0.5 * std::sin(2.0 * M_PI * 440.0 * i / samplerate));
      for (int c = 0; c < channels; c++) {
        samples[i * channels + c] = value;
      }
    }

    file.write(samples.data(), samples.size());
  }

  const std::string test_audio_file_ =
    (std::filesystem::temp_directory_path() / "test_audio.wav").string();
};

/**
 * Test basic AudioStream construction and destruction.
 */
TEST_F(AudioStreamTest, ConstructDestruct)
{
    auto stream = std::make_unique<AudioStream>(
        nullptr,  // No source
        nullptr,  // No sink
        "test_stream"
    );

    EXPECT_FALSE(stream->stopping());
    EXPECT_EQ(stream->description(), "test_stream");
}

/**
 * Test AudioStream queue operations.
 */
TEST_F(AudioStreamTest, QueueOperations)
{
    auto stream = std::make_unique<AudioStream>(
        nullptr,
        nullptr,
        "test_stream",
        100  // 100 frames
    );

    // Create test audio data
    std::vector<uint8_t> test_data(100, 0x42);

    // Push to queue
    EXPECT_TRUE(stream->push_chunk(test_data));
    EXPECT_EQ(stream->queued_chunks(), 1u);
    EXPECT_LT(stream->queue_room(), AUDIO_QUEUE_SIZE);

    // Pop from queue
    std::vector<uint8_t> retrieved_data;
    EXPECT_TRUE(stream->pop_chunk(retrieved_data));
    EXPECT_EQ(retrieved_data.size(), test_data.size());
    EXPECT_EQ(retrieved_data, test_data);
    EXPECT_EQ(stream->queued_chunks(), 0u);
}

/**
 * Test AudioStream queue full behavior.
 */
TEST_F(AudioStreamTest, QueueFull)
{
    auto stream = std::make_unique<AudioStream>(
        nullptr,
        nullptr,
        "test_stream"
    );

    std::vector<uint8_t> test_data(100, 0x42);

    // Fill the queue
    size_t pushed = 0;
    while (stream->push_chunk(test_data)) {
    pushed++;
    }

    EXPECT_GT(pushed, 0u);
    EXPECT_EQ(stream->queue_room(), 0u);

    // Try to push one more - should fail
    EXPECT_FALSE(stream->push_chunk(test_data));
}

/**
 * Test AudioStream queue empty behavior.
 */
TEST_F(AudioStreamTest, QueueEmpty)
{
    auto stream = std::make_unique<AudioStream>(
        nullptr,
        nullptr,
        "test_stream"
    );

    std::vector<uint8_t> retrieved_data;

    // Pop from empty queue should fail
    EXPECT_FALSE(stream->pop_chunk(retrieved_data));
    EXPECT_EQ(stream->queued_chunks(), 0u);
}

/**
 * Chunks keep their size and contents as the queue's buffers are reused, lap after lap, with
 * chunks of different sizes in the same buffers, and the empty end marker among them.
 */
TEST_F(AudioStreamTest, QueueReusesBuffers)
{
    auto stream = std::make_unique<AudioStream>(nullptr, nullptr, "test_stream");
    std::vector<uint8_t> chunk;
    std::vector<uint8_t> popped;
    for (int lap = 0; lap < 3; ++lap) {
      // Fill the queue, then empty it
    for (int i = 0; i < AUDIO_QUEUE_SIZE; ++i) {
      chunk.assign(static_cast<std::size_t>((i * 37 + lap * 11) % 300),
          static_cast<uint8_t>(i + lap));
      ASSERT_TRUE(stream->push_chunk(chunk)) << "lap " << lap << ", chunk " << i;
    }
    EXPECT_FALSE(stream->push_chunk(chunk));
    for (int i = 0; i < AUDIO_QUEUE_SIZE; ++i) {
      ASSERT_TRUE(stream->pop_chunk(popped));
      EXPECT_EQ(popped, std::vector<uint8_t>(static_cast<std::size_t>((i * 37 + lap * 11) % 300),
          static_cast<uint8_t>(i + lap))) << "lap " << lap << ", chunk " << i;
    }
    EXPECT_FALSE(stream->pop_chunk(popped));
    EXPECT_EQ(stream->queue_room(), static_cast<std::size_t>(AUDIO_QUEUE_SIZE));
    }
}

/**
 * Once its buffers have room (reserve_chunks()), the queue moves chunks without allocating, as
 * the device threads need: they must not wait on the allocator's locks.
 */
TEST_F(AudioStreamTest, QueueDoesNotAllocate)
{
#ifdef _WIN32
    // The library allocates through its own DLL's operator new, which this one does not replace
    GTEST_SKIP() << "Allocations in the library are not counted on Windows";
#endif
    constexpr std::size_t BYTES = 480 * 2 * sizeof(float);
    auto stream = std::make_unique<AudioStream>(nullptr, nullptr, "test_stream");
    stream->reserve_chunks(BYTES);
    std::vector<uint8_t> chunk(BYTES, 0x5a);
    std::vector<uint8_t> popped;
    popped.reserve(BYTES);

    allocation_count = 0;
    allocation_counting = true;
    for (int lap = 0; lap < 3; ++lap) {
    while (stream->push_chunk(chunk)) {
    }
    while (stream->pop_chunk(popped)) {
    }
    }
    for (int i = 0; i < 1000; ++i) {
    stream->push_chunk(chunk);
    stream->pop_chunk(popped);
    }
    stream->end_stream();
    stream->pop_chunk(popped);
    allocation_counting = false;

    EXPECT_EQ(allocation_count, 0u);
    EXPECT_TRUE(popped.empty());  // the end marker
}

/**
 * Test AudioStream shutdown mechanism.
 */
TEST_F(AudioStreamTest, Shutdown)
{
    auto stream = std::make_unique<AudioStream>(
        nullptr,
        nullptr,
        "test_stream"
    );

    EXPECT_FALSE(stream->stopping());

    stream->shutdown();

    EXPECT_TRUE(stream->stopping());
    EXPECT_TRUE(stream->finished());
}

/**
 * Test that a shutdown request wakes a sink waiting for audio.
 */
TEST_F(AudioStreamTest, RequestShutdownWakesWaitingSink)
{
  auto stream = std::make_unique<AudioStream>(nullptr, nullptr, "test_stream");
  std::atomic<bool> woke{false};
  std::thread sink([&] {
      stream->wait_for_data();
      woke.store(true);
    });
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_FALSE(woke.load()) << "nothing has been queued";
  stream->request_shutdown();
  sink.join();  // Hangs, and the test times out, if the sink is not woken
  EXPECT_TRUE(woke.load());
}

/**
 * Test SndFileSource opens and reads audio file.
 */
TEST_F(AudioStreamTest, SndFileSourceOpen)
{
    createTestAudioFile(test_audio_file_);

    SndFileSource source(test_audio_file_);
    auto result = source.open();

    EXPECT_FALSE(result.has_value()) << "Open should succeed";
    EXPECT_TRUE(source.sndfileh_);
    EXPECT_EQ(source.sndfileh_.samplerate(), 48000);
    EXPECT_EQ(source.sndfileh_.channels(), 2);
}

/**
 * Test SndFileSource fails to open non-existent file.
 */
TEST_F(AudioStreamTest, SndFileSourceOpenFailure)
{
    SndFileSource source("/nonexistent/file.wav");
    auto result = source.open();

    EXPECT_TRUE(result.has_value()) << "Open should fail";
}

/**
 * Wait until done() is true, checking every 10 ms, for at most timeout. Tests wait this way,
 * not for a set time, so that they pass on slow or busy machines. True if done() became true.
 */
template<typename Done>
static bool wait_for(Done done, std::chrono::milliseconds timeout = std::chrono::seconds(10))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}

/**
 * Test SndFileSource reads and pushes data to queue.
 */
TEST_F(AudioStreamTest, SndFileSourceRead)
{
    createTestAudioFile(test_audio_file_);

    auto source = std::make_unique<SndFileSource>(test_audio_file_);
    ASSERT_FALSE(source->open().has_value());

    auto stream = std::make_unique<AudioStream>(
        std::move(source),
        nullptr,  // No sink
        "test_stream",
        100  // Small frames for quick test
    );

    stream->start();

    // Should push data to the queue. Waits for it, as a busy machine may start the source late.
    EXPECT_TRUE(wait_for([&] {return stream->queued_chunks() > 0;}));

    stream->shutdown();
}

/**
 * Test AudioStream with both source and sink (null terminals for simplicity).
 */
TEST_F(AudioStreamTest, SourceAndSink)
{
    createTestAudioFile(test_audio_file_);

    auto source = std::make_unique<SndFileSource>(test_audio_file_);
    ASSERT_FALSE(source->open().has_value());

    // For this test, we'll just verify the stream can be created and started
    // without a real sink (since we need mocked ALSA for a real sink)
    auto stream = std::make_unique<AudioStream>(
        std::move(source),
        nullptr,
        "test_stream",
        100
    );

    stream->start();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    stream->shutdown();

    // Test passes if no crash
    SUCCEED();
}

/**
 * Test format conversion helper functions.
 */
TEST_F(AudioStreamTest, FormatConversion)
{
    // Test sample size calculation
    EXPECT_EQ(sample_size_from_sfg_format(SFG_SHORT), 2);
    EXPECT_EQ(sample_size_from_sfg_format(SFG_INT), 4);
    EXPECT_EQ(sample_size_from_sfg_format(SFG_FLOAT), 4);
    EXPECT_EQ(sample_size_from_sfg_format(SFG_DOUBLE), 8);
}

/**
 * Test the read type chosen for each sndfile format.
 */
TEST_F(AudioStreamTest, SndfileFormatMapping)
{
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_WAV | SF_FORMAT_PCM_U8), SFG_BYTE);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_WAV | SF_FORMAT_PCM_16), SFG_SHORT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_WAV | SF_FORMAT_PCM_24), SFG_INT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_WAV | SF_FORMAT_FLOAT), SFG_FLOAT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_WAV | SF_FORMAT_DOUBLE), SFG_DOUBLE);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_FLAC | SF_FORMAT_PCM_16), SFG_SHORT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_OGG | SF_FORMAT_VORBIS), SFG_INT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_OGG | SF_FORMAT_OPUS), SFG_INT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SNDFILE_FORMAT_MPEG | SNDFILE_FORMAT_MPEG_LAYER_III),
    SFG_SHORT);
  // Apple Lossless: the narrowest type that holds the stored bit depth
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_CAF | SF_FORMAT_ALAC_16), SFG_SHORT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_CAF | SF_FORMAT_ALAC_20), SFG_INT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_CAF | SF_FORMAT_ALAC_24), SFG_INT);
  EXPECT_EQ(sfg_format_from_sndfile_format(SF_FORMAT_CAF | SF_FORMAT_ALAC_32), SFG_INT);
}

/**
 * Test decoding an Apple Lossless (ALAC in CAF) file through SndFileSource's path,
 * AudioStream::process_fileh. ALAC cannot be decoded until the file is closed, so it is
 * only usable from files, not as an AudioChunk message format.
 */
TEST_F(AudioStreamTest, SndFileSourceDecodesAppleLossless)
{
  const std::string path =
    (std::filesystem::temp_directory_path() / "test_audio_alac.caf").string();
  const int samplerate = 48000;
  const int channels = 2;
  const int frames = samplerate / 4;  // 0.25 s, since process_fileh paces in real time

  // A different tone per channel, so channel order errors show up
  std::vector<short> original(static_cast<size_t>(frames) * channels);
  for (int f = 0; f < frames; ++f) {
    for (int c = 0; c < channels; ++c) {
      original[static_cast<size_t>(f) * channels + c] = static_cast<short>(
        16384 * std::sin(2.0 * M_PI * 440.0 * (c + 1) * f / samplerate));
    }
  }
  {
    SndfileHandle file(path, SFM_WRITE, SF_FORMAT_CAF | SF_FORMAT_ALAC_16, channels, samplerate);
    ASSERT_FALSE(file.error()) << file.strError();
    ASSERT_EQ(file.writef(original.data(), frames), frames);
  }  // closing the file writes the ALAC packet table

  auto source = std::make_unique<SndFileSource>(path);
  SndFileSource * source_raw = source.get();
  ASSERT_FALSE(source->open().has_value());
  EXPECT_EQ(source_raw->sndfileh_.format() & SF_FORMAT_SUBMASK, SF_FORMAT_ALAC_16);

  const int chunk_frames = 2400;  // fewer chunks than the queue holds, so none are dropped
  AudioStream stream(std::move(source), nullptr, "alac_test", chunk_frames);
  testing::internal::CaptureStdout();
  stream.process_fileh(source_raw->sndfileh_);
  std::string output = testing::internal::GetCapturedStdout();
  EXPECT_EQ(output.find("Unsupported sndfile sub-format"), std::string::npos);

  // With no sink, chunks are float
  std::vector<float> decoded;
  std::vector<uint8_t> chunk;
  while (stream.pop_chunk(chunk)) {
    const float * values = reinterpret_cast<const float *>(chunk.data());
    decoded.insert(decoded.end(), values, values + chunk.size() / sizeof(float));
  }
  std::remove(path.c_str());

  ASSERT_EQ(decoded.size(), original.size());
  float max_error = 0.0f;
  for (size_t i = 0; i < original.size(); ++i) {
    // False positive: cppcheck does not know the ASSERT_EQ above returns on a size mismatch
    // cppcheck-suppress containerOutOfBounds
    max_error = std::max(max_error, std::fabs(decoded[i] - original[i] / 32768.0f));
  }
  EXPECT_LE(max_error, 1.0f / 32768);
}

/**
 * Play a looping SndFileSource of the file at path for a while, and check that it plays the
 * file over and over, crossfading its end into its start at each seam. Expected audio comes
 * from decoding the file straight through, so lossy formats are checked too.
 */
static void check_loop(const std::string & path)
{
  std::vector<float> original;
  int samplerate;
  {
    SndfileHandle file(path);
    ASSERT_FALSE(file.error()) << file.strError();
    ASSERT_EQ(file.channels(), 1);
    samplerate = file.samplerate();
    original.resize(file.frames());
    ASSERT_EQ(file.readf(original.data(), file.frames()), file.frames());
  }
  const int frames = static_cast<int>(original.size());
  const int fade = samplerate * LOOP_CROSSFADE_MS / 1000;
  ASSERT_LE(fade, frames / 2);

  // The file up to the seam, then for each pass the seam (the end fading out over the start
  // fading in) and the file from just after the start to the seam
  std::vector<double> expected(original.begin(), original.end() - fade);
  for (int pass = 0; pass < 3; ++pass) {
    for (int f = 0; f < fade; ++f) {
      const double t = (f + 0.5) / fade * M_PI / 2;
      expected.push_back(original[frames - fade + f] * std::cos(t) + original[f] * std::sin(t));
    }
    expected.insert(expected.end(), original.begin() + fade, original.end() - fade);
  }

  auto source = std::make_unique<SndFileSource>(path);
  source->loop_ = true;
  ASSERT_FALSE(source->open().has_value());
  AudioStream stream(std::move(source), nullptr, "loop_test", 300);
  ASSERT_FALSE(stream.start().has_value());
  // Past two seams (the files play for 250 ms), but fewer chunks than the queue holds. Waits
  // for the chunks rather than a set time, as a busy machine may start the source late.
  const size_t enough_chunks = static_cast<size_t>(2 * frames - fade) / 300 + 1;
  EXPECT_TRUE(wait_for([&] {return stream.queued_chunks() >= enough_chunks;}));
  stream.shutdown();

  // With no sink, chunks are float
  std::vector<float> decoded;
  std::vector<uint8_t> chunk;
  while (stream.pop_chunk(chunk)) {
    const float * values = reinterpret_cast<const float *>(chunk.data());
    decoded.insert(decoded.end(), values, values + chunk.size() / sizeof(float));
  }

  ASSERT_GT(decoded.size(), static_cast<size_t>(2 * frames - fade));
  ASSERT_LE(decoded.size(), expected.size());
  for (size_t i = 0; i < decoded.size(); ++i) {
    ASSERT_NEAR(decoded[i], expected[i], 1e-5) << "at sample " << i;
  }
}

/**
 * Write a 250 ms mono test file in format at path: distinct sample values, so that misplaced
 * audio is detected, as a tone that lossy codecs keep.
 */
static void write_loop_file(const std::string & path, int format)
{
  const int samplerate = 8000;
  std::vector<float> samples(samplerate / 4);
  for (size_t f = 0; f < samples.size(); ++f) {
    samples[f] = static_cast<float>(0.5 * std::sin(2 * M_PI * 300 * f / samplerate) *
      (0.5 + static_cast<double>(f) / samples.size()));
  }
  SndfileHandle file(path, SFM_WRITE, format, 1, samplerate);
  ASSERT_FALSE(file.error()) << file.strError();
  ASSERT_EQ(file.writef(samples.data(), samples.size()), static_cast<sf_count_t>(samples.size()));
}

TEST_F(AudioStreamTest, SndFileSourceLoopsWav)
{
  const std::string path =
    (std::filesystem::temp_directory_path() / "test_audio_loop.wav").string();
  write_loop_file(path, SF_FORMAT_WAV | SF_FORMAT_PCM_16);
  check_loop(path);
  std::remove(path.c_str());
}

// Ogg Vorbis, for which libsndfile does not seek accurately inside the file
TEST_F(AudioStreamTest, SndFileSourceLoopsOggVorbis)
{
  const std::string path =
    (std::filesystem::temp_directory_path() / "test_audio_loop.ogg").string();
  write_loop_file(path, SF_FORMAT_OGG | SF_FORMAT_VORBIS);
  check_loop(path);
  std::remove(path.c_str());
}

/**
 * Test that a stream into a MessageSink, as used by audio2_capture_node and
 * audio2_play_remote_node, can resolve its samplerate and channel count.
 */
TEST_F(AudioStreamTest, MessageSinkStreamParametersResolve)
{
  createTestAudioFile(test_audio_file_, 48000, 2);
  auto node = std::make_shared<rclcpp::Node>("message_sink_test");
  auto publisher = node->create_publisher<audio2_stream_msgs::msg::AudioChunk>("test_chunks", 10);

  auto source = std::make_unique<SndFileSource>(test_audio_file_);
  ASSERT_FALSE(source->open().has_value());
  auto sink = std::make_unique<MessageSink>("test_chunks", DEFAULT_CHUNKS, publisher, "test");
  EXPECT_TRUE(sink->are_parms_bound_);

  AudioStream stream(std::move(source), std::move(sink), "message sink test");
  auto result = stream.fix_parms();
  EXPECT_FALSE(result.has_value()) << *result;
  EXPECT_EQ(stream.samplerate(), 48000);
  EXPECT_EQ(stream.channels(), 2);
}

/**
 * Test that a stream into a MessageSink that plays to its end reports sink_done(), which
 * audio2_play_remote_node uses to finish and remove the stream, since a MessageSink does
 * not finish the stream itself.
 */
TEST_F(AudioStreamTest, MessageSinkStreamReportsSinkDone)
{
  const std::string path =
    (std::filesystem::temp_directory_path() / "test_audio_short.wav").string();
  {
    std::vector<short> samples(4800);  // 0.1 s
    SndfileHandle file(path, SFM_WRITE, SF_FORMAT_WAV | SF_FORMAT_PCM_16, 1, 48000);
    ASSERT_FALSE(file.error()) << file.strError();
    file.write(samples.data(), samples.size());
  }
  auto node = std::make_shared<rclcpp::Node>("message_sink_done_test");
  auto publisher = node->create_publisher<audio2_stream_msgs::msg::AudioChunk>("done_chunks", 10);

  auto source = std::make_unique<SndFileSource>(path);
  ASSERT_FALSE(source->open().has_value());
  auto sink = std::make_unique<MessageSink>("done_chunks", DEFAULT_CHUNKS, publisher, "test");
  AudioStream stream(std::move(source), std::move(sink), "sink done test");
  ASSERT_FALSE(stream.start().has_value());

  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!stream.sink_done() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::remove(path.c_str());
  ASSERT_TRUE(stream.sink_done());
  EXPECT_FALSE(stream.finished());

  stream.shutdown();
  EXPECT_TRUE(stream.finished());
}

/**
 * Test that a MessageSink stamps its chunks with the clock it is given (the node's, in the
 * nodes), not the system time, and gives each, the end of stream too, its frame.
 */
TEST_F(AudioStreamTest, MessageSinkStampsWithItsClockAndFrame)
{
  const std::string path =
    (std::filesystem::temp_directory_path() / "test_audio_clock.wav").string();
  {
    std::vector<short> samples(4800);  // 0.1 s
    SndfileHandle file(path, SFM_WRITE, SF_FORMAT_WAV | SF_FORMAT_PCM_16, 1, 48000);
    ASSERT_FALSE(file.error()) << file.strError();
    file.write(samples.data(), samples.size());
  }
  auto node = std::make_shared<rclcpp::Node>("message_sink_clock_test");
  auto publisher = node->create_publisher<audio2_stream_msgs::msg::AudioChunk>("clock_chunks",
      100);
  std::vector<builtin_interfaces::msg::Time> stamps;
  std::vector<std::string> frames;
  bool eos = false;
  auto subscription = node->create_subscription<audio2_stream_msgs::msg::AudioChunk>(
    "clock_chunks", 100, [&](const audio2_stream_msgs::msg::AudioChunk & chunk) {
      stamps.push_back(chunk.header.stamp);
      frames.push_back(chunk.header.frame_id);
      eos = eos || chunk.stream.sequence == chunk.stream.SEQUENCE_EOS;
    });

  // Steady time counts from boot, so it is far from the system time
  auto clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  auto source = std::make_unique<SndFileSource>(path);
  ASSERT_FALSE(source->open().has_value());
  auto sink = std::make_unique<MessageSink>("clock_chunks", DEFAULT_CHUNKS, publisher, "test",
      audio2_stream_msgs::msg::StreamHeader::HANDLE_MIX, clock, "mic_link");
  AudioStream stream(std::move(source), std::move(sink), "clock test");
  ASSERT_FALSE(stream.start().has_value());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!eos && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(10));
  }
  stream.shutdown();
  std::remove(path.c_str());
  ASSERT_TRUE(eos);
  ASSERT_GE(stamps.size(), 2u);
  const double steady_now = clock->now().seconds();
  for (const auto & stamp : stamps) {
    const double seconds = rclcpp::Time(stamp, RCL_STEADY_TIME).seconds();
    EXPECT_LE(seconds, steady_now);
    EXPECT_GT(seconds, steady_now - 10.0);
  }
  for (const auto & frame : frames) {
    EXPECT_EQ(frame, "mic_link");
  }
}

/**
 * Test that a MessageSink, as the capture and play-remote nodes use, publishes chunks whose header
 * gives their format, and whose audio decodes to all of the file's frames, in every encoding its
 * chunk_encoding parameter offers.
 */
TEST_F(AudioStreamTest, MessageSinkPublishesDecodableChunks)
{
  using audio2_stream_msgs::msg::AudioChunk;
  createTestAudioFile(test_audio_file_, 24000, 2);  // 1 s
  for (const std::string name : {"s16le", "f32le", "wav", "flac"}) {
    SCOPED_TRACE(name);
    const auto encoding = audio2_stream::parse_chunk_encoding(name);
    ASSERT_TRUE(encoding.has_value());
    auto node = std::make_shared<rclcpp::Node>("message_sink_encoding_test");
    const std::string topic = "encoded_chunks_" + name;
    auto publisher = node->create_publisher<AudioChunk>(topic, 200);
    std::size_t frames = 0;
    std::vector<std::string> errors;
    bool eos = false;
    auto subscription = node->create_subscription<AudioChunk>(topic, 200,
        [&](const AudioChunk & chunk) {
          if (chunk.stream.sequence == chunk.stream.SEQUENCE_EOS) {
            eos = true;
            return;
          }
          EXPECT_EQ(chunk.stream.encoding, encoding->encoding);
          EXPECT_EQ(chunk.stream.sample_rate, 24000u);
          EXPECT_EQ(chunk.stream.channels, 2u);
          audio2_stream::DecodedAudio audio;
          if (auto err = audio2_stream::decode_chunk_audio(chunk, audio)) {
            errors.push_back(*err);
            return;
          }
          EXPECT_EQ(audio.samplerate, 24000);
          EXPECT_EQ(audio.channels, 2);
          frames += audio.frames();
        });

    auto source = std::make_unique<SndFileSource>(test_audio_file_);
    ASSERT_FALSE(source->open().has_value());
    auto sink = std::make_unique<MessageSink>(topic, *encoding, publisher, "test");
    AudioStream stream(std::move(source), std::move(sink), "encoding test", 480);
    ASSERT_FALSE(stream.start().has_value());

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!eos && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(std::chrono::milliseconds(10));
    }
    stream.shutdown();
    ASSERT_TRUE(eos);
    EXPECT_TRUE(errors.empty()) << errors.front();
    EXPECT_EQ(frames, 24000u);
  }
}

/**
 * Test that destroying a stream that is still running stops it and waits for its threads,
 * rather than waiting forever for a source that never ends (a looping file).
 */
TEST_F(AudioStreamTest, DestroyingRunningStreamStopsIt)
{
  createTestAudioFile(test_audio_file_, 48000, 1);
  auto node = std::make_shared<rclcpp::Node>("destroy_running_test");
  auto publisher = node->create_publisher<audio2_stream_msgs::msg::AudioChunk>(
    "destroy_chunks", 10);
  auto source = std::make_unique<SndFileSource>(test_audio_file_);
  source->loop_ = true;
  auto stream = std::make_unique<AudioStream>(std::move(source),
      std::make_unique<MessageSink>("destroy_chunks", DEFAULT_CHUNKS, publisher, "test"),
      "destroy test");
  ASSERT_FALSE(stream->start().has_value());
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const auto start = std::chrono::steady_clock::now();
  stream.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2));
}

/**
 * Test buffer vector creation for format conversion.
 */
TEST_F(AudioStreamTest, ConvertBufferCreation)
{
    std::vector<uint8_t> read_buffer;
    std::vector<uint8_t> write_buffer;

    int samples = 1000;
    auto result = create_convert_vectors(SFG_SHORT, SFG_FLOAT, samples, read_buffer, write_buffer);
    ASSERT_FALSE(result.has_value()) << "Failed to create convert vectors: " << result.value();

    EXPECT_EQ(read_buffer.size(), samples * sizeof(short));
    EXPECT_EQ(write_buffer.size(), samples * sizeof(float));
}

/**
 * Test actual type conversion between formats.
 */
TEST_F(AudioStreamTest, TypeConversion)
{
    std::vector<uint8_t> read_buffer;
    std::vector<uint8_t> write_buffer;

    int samples = 100;
    auto result = create_convert_vectors(SFG_SHORT, SFG_FLOAT, samples, read_buffer, write_buffer);
    ASSERT_FALSE(result.has_value()) << "Failed to create convert vectors: " << result.value();

    // Fill read buffer with test data (16-bit shorts)
    short * short_data = reinterpret_cast<short *>(read_buffer.data());
    for (int i = 0; i < samples; i++) {
    short_data[i] = static_cast<short>(i * 100);
    }

    // Convert
    int converted = convert_types(SFG_SHORT, SFG_FLOAT, read_buffer.data(), write_buffer.data(),
    samples);

    EXPECT_EQ(converted, samples);

    // Verify conversion
    float * float_data = reinterpret_cast<float *>(write_buffer.data());
    for (int i = 0; i < samples; i++) {
    float expected = static_cast<float>(short_data[i]) / 32768.0f;
    EXPECT_NEAR(float_data[i], expected, 0.0001f);
    }
}

/**
 * Test thread safety with concurrent queue access.
 */
TEST_F(AudioStreamTest, ConcurrentQueueAccess)
{
    auto stream = std::make_unique<AudioStream>(
        nullptr,
        nullptr,
        "test_stream"
    );

    std::atomic<bool> done{false};
    std::atomic<int> push_count{0};
    std::atomic<int> pop_count{0};

    // Producer thread
    std::thread producer([&]() {
      std::vector<uint8_t> data(100, 0x42);
      for (int i = 0; i < 50; i++) {
        if (stream->push_chunk(data)) {
          push_count++;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(100));
      }
    });

    // Consumer thread
    std::thread consumer([&]() {
      std::vector<uint8_t> data;
      for (int i = 0; i < 50; i++) {
        if (stream->pop_chunk(data)) {
          pop_count++;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(150));
      }
    });

    producer.join();
    consumer.join();

    EXPECT_GT(push_count.load(), 0);
    EXPECT_GT(pop_count.load(), 0);
    // Note: pop_count may be less than push_count due to timing
}

namespace
{

// A terminal with fixed parameters that does nothing when run, for driving a stream's
// source methods directly
class FixedTerminal : public AudioTerminal
{
public:
  FixedTerminal(int samplerate, int channels, SfgRwFormat rw_format)
  {
    config_ranges_->samplerate_values = {samplerate};
    config_ranges_->channel_values = {channels};
    rw_format_ = rw_format;
    are_parms_bound_ = true;
  }

  void run(AudioStream *) override {}
};

constexpr int RAW_RATE = 16000;
constexpr int RAW_CHUNK_FRAMES = 160;  // 10 ms at RAW_RATE
constexpr std::size_t FLOAT_BYTES = sizeof(float);

// A stream from 16-bit samples to a float sink, at RAW_RATE with RAW_CHUNK_FRAMES-frame chunks
std::unique_ptr<AudioStream> make_raw_stream(int channels)
{
  return std::make_unique<AudioStream>(
    std::make_unique<FixedTerminal>(RAW_RATE, channels, SFG_SHORT),
    std::make_unique<FixedTerminal>(RAW_RATE, channels, SFG_FLOAT),
    "raw source test", RAW_CHUNK_FRAMES);
}

// Distinct sample values, so that reordered or repeated audio is detected
std::vector<int16_t> ramp(std::size_t samples)
{
  std::vector<int16_t> values(samples);
  for (std::size_t i = 0; i < samples; i++) {
    values[i] = static_cast<int16_t>(static_cast<int>(i * 7 % 30000) - 15000);
  }
  return values;
}

// The float samples the sink should receive for these 16-bit samples
std::vector<float> as_float(const std::vector<int16_t> & samples)
{
  std::vector<float> converted(samples.size());
  EXPECT_EQ(convert_types(SFG_SHORT, SFG_FLOAT, samples.data(), converted.data(),
    samples.size()), static_cast<int>(samples.size()));
  return converted;
}

// Pop every queued chunk
std::vector<std::vector<uint8_t>> pop_all(AudioStream & stream)
{
  std::vector<std::vector<uint8_t>> chunks;
  std::vector<uint8_t> chunk;
  while (stream.pop_chunk(chunk)) {
    chunks.push_back(chunk);
  }
  return chunks;
}

// The float samples of the chunks, in order
std::vector<float> join_floats(const std::vector<std::vector<uint8_t>> & chunks)
{
  std::vector<float> samples;
  for (const auto & chunk : chunks) {
    std::size_t start = samples.size();
    samples.resize(start + chunk.size() / FLOAT_BYTES);
    std::memcpy(samples.data() + start, chunk.data(), chunk.size());
  }
  return samples;
}

double elapsed_ms(std::chrono::steady_clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
         .count();
}

}  // namespace

/**
 * Test that audio pushed in pieces of any size is queued in order, in whole chunks, with the
 * remainder queued by the flush.
 */
TEST_F(AudioStreamTest, PushSourceAudioOddSizedPieces)
{
  auto stream = make_raw_stream(1);
  auto samples = ramp(1000);
  std::size_t offset = 0;
  for (std::size_t piece : {1, 159, 1, 239, 400, 200}) {
    auto result = stream->push_source_audio(samples.data() + offset, piece, SFG_SHORT);
    ASSERT_FALSE(result.has_value()) << *result;
    offset += piece;
  }
  ASSERT_EQ(offset, samples.size());
  EXPECT_EQ(stream->queued_chunks(), 6u) << "6 whole chunks, 40 frames kept";

  auto result = stream->flush_source_audio();
  ASSERT_FALSE(result.has_value()) << *result;

  auto chunks = pop_all(*stream);
  ASSERT_EQ(chunks.size(), 7u);
  for (std::size_t i = 0; i < 6; i++) {
    EXPECT_EQ(chunks[i].size(), RAW_CHUNK_FRAMES * FLOAT_BYTES) << "chunk " << i;
  }
  EXPECT_EQ(chunks[6].size(), 40 * FLOAT_BYTES);
  EXPECT_EQ(join_floats(chunks), as_float(samples));
}

/**
 * Test that frames hold one sample per channel.
 */
TEST_F(AudioStreamTest, PushSourceAudioStereo)
{
  auto stream = make_raw_stream(2);
  auto samples = ramp(250 * 2);
  auto result = stream->push_source_audio(samples.data(), 250, SFG_SHORT);
  ASSERT_FALSE(result.has_value()) << *result;
  result = stream->flush_source_audio();
  ASSERT_FALSE(result.has_value()) << *result;

  auto chunks = pop_all(*stream);
  ASSERT_EQ(chunks.size(), 2u);
  EXPECT_EQ(chunks[0].size(), RAW_CHUNK_FRAMES * 2 * FLOAT_BYTES);
  EXPECT_EQ(chunks[1].size(), 90 * 2 * FLOAT_BYTES);
  EXPECT_EQ(join_floats(chunks), as_float(samples));
}

/**
 * Test that flushing with no partial chunk queues nothing.
 */
TEST_F(AudioStreamTest, FlushSourceAudioWithNothingKept)
{
  auto stream = make_raw_stream(1);
  auto samples = ramp(2 * RAW_CHUNK_FRAMES);
  ASSERT_FALSE(stream->push_source_audio(samples.data(), samples.size(), SFG_SHORT));
  ASSERT_FALSE(stream->flush_source_audio());
  ASSERT_FALSE(stream->flush_source_audio());
  EXPECT_EQ(pop_all(*stream).size(), 2u);
}

/**
 * Test that a change of sample format queues the audio kept in the old format first.
 */
TEST_F(AudioStreamTest, PushSourceAudioFormatChange)
{
  auto stream = make_raw_stream(1);
  auto shorts = ramp(10);
  auto floats = as_float(ramp(20));
  ASSERT_FALSE(stream->push_source_audio(shorts.data(), shorts.size(), SFG_SHORT));
  ASSERT_FALSE(stream->push_source_audio(floats.data() + 10, 10, SFG_FLOAT));
  ASSERT_FALSE(stream->flush_source_audio());

  auto chunks = pop_all(*stream);
  ASSERT_EQ(chunks.size(), 2u);
  EXPECT_EQ(join_floats(chunks), floats);
}

/**
 * Test that push_source_audio() keeps real time when the source takes a little time per chunk:
 * lateness under SOURCE_RESCHEDULE_MS is caught up, not lost on every chunk, which would run
 * the source slower than the device plays and drain its buffer.
 */
TEST_F(AudioStreamTest, PushSourceAudioKeepsRealTime)
{
  // The bound below catches losing a millisecond a chunk. GitHub's hosted runners are VMs that
  // stall a thread for more than SOURCE_RESCHEDULE_MS several times a second, which costs far
  // more; PushSourceAudioPacedToRealTime still checks that pacing is not faster than real time.
  if (std::getenv("GITHUB_ACTIONS") != nullptr) {
    GTEST_SKIP() << "Hosted CI runners stall threads for longer than this test's bound allows";
  }
  const int samplerate = 48000;
  const int chunk_frames = 480;  // 10 ms
  const int chunks = 50;
  AudioStream stream(
    std::make_unique<FixedTerminal>(samplerate, 1, SFG_FLOAT),
    std::make_unique<FixedTerminal>(samplerate, 1, SFG_FLOAT),
    "pacing_test", chunk_frames);
  std::vector<float> chunk(chunk_frames, 0.0f);

  auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < chunks; ++i) {
    // The source's work per chunk. Busy-wait rather than sleep: a sleep can take much longer
    // than asked (about 15.6 ms on Windows' default timer), more than a chunk lasts.
    const auto work_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(1);
    while (std::chrono::steady_clock::now() < work_end) {
    }
    ASSERT_FALSE(stream.push_source_audio(chunk.data(), chunk_frames, SFG_FLOAT).has_value());
  }
  auto elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - start).count();

  // Real time is 500 ms; losing the 1 ms of work on every chunk would take 550 ms or more
  EXPECT_LT(elapsed, 500.0 + 25.0);
  EXPECT_GE(elapsed, 500.0 - 15.0);
  EXPECT_EQ(stream.queued_chunks(), static_cast<size_t>(chunks));
}

/**
 * Test that audio is discarded once the stream is shutting down.
 */
TEST_F(AudioStreamTest, PushSourceAudioDiscardedAfterShutdown)
{
  auto stream = make_raw_stream(1);
  auto samples = ramp(1000);
  ASSERT_FALSE(stream->push_source_audio(samples.data(), 100, SFG_SHORT));
  stream->request_shutdown();
  ASSERT_FALSE(stream->push_source_audio(samples.data() + 100, 900, SFG_SHORT));
  ASSERT_FALSE(stream->flush_source_audio());
  EXPECT_EQ(pop_all(*stream).size(), 0u);
}

/**
 * Test that the source is held to real time.
 */
TEST_F(AudioStreamTest, PushSourceAudioPacedToRealTime)
{
  auto stream = make_raw_stream(1);
  auto samples = ramp(10 * RAW_CHUNK_FRAMES);  // 100 ms
  auto start = std::chrono::steady_clock::now();
  ASSERT_FALSE(stream->push_source_audio(samples.data(), samples.size(), SFG_SHORT));
  EXPECT_GE(elapsed_ms(start), 90.0);
}

/**
 * Test that a source that falls behind is paced from when it resumes, rather than catching up
 * with a burst of chunks.
 */
TEST_F(AudioStreamTest, PushSourceAudioNoBurstAfterStall)
{
  auto stream = make_raw_stream(1);
  auto samples = ramp(6 * RAW_CHUNK_FRAMES);
  ASSERT_FALSE(stream->push_source_audio(samples.data(), RAW_CHUNK_FRAMES, SFG_SHORT));
  // The source stalls for longer than the audio it then delivers
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto start = std::chrono::steady_clock::now();
  ASSERT_FALSE(stream->push_source_audio(samples.data() + RAW_CHUNK_FRAMES,
    5 * RAW_CHUNK_FRAMES, SFG_SHORT));
  EXPECT_GE(elapsed_ms(start), 45.0);
}

// Fill the stream's queue with one-sample chunks, so that the next push finds it full
void fill_queue(AudioStream & stream)
{
  std::vector<uint8_t> filler(FLOAT_BYTES, 0);
  while (stream.push_chunk(filler)) {
  }
}

/**
 * Test that a source waits for room in a full queue rather than dropping its audio.
 */
TEST_F(AudioStreamTest, PushSourceAudioWaitsForRoom)
{
  auto stream = make_raw_stream(1);
  fill_queue(*stream);
  auto samples = ramp(RAW_CHUNK_FRAMES);
  std::optional<std::string> result;
  auto start = std::chrono::steady_clock::now();
  std::thread producer([&] {
      result = stream->push_source_audio(samples.data(), samples.size(), SFG_SHORT);
    });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  std::vector<uint8_t> chunk;
  ASSERT_TRUE(stream->pop_chunk(chunk));  // Make room for one chunk
  producer.join();
  EXPECT_GE(elapsed_ms(start), 45.0);
  ASSERT_FALSE(result.has_value()) << *result;

  auto chunks = pop_all(*stream);
  ASSERT_FALSE(chunks.empty());
  EXPECT_EQ(join_floats({chunks.back()}), as_float(samples)) << "the chunk should be queued last";
}

/**
 * Test that shutting the stream down ends a source's wait for room in a full queue.
 */
TEST_F(AudioStreamTest, PushSourceAudioWaitEndsOnShutdown)
{
  auto stream = make_raw_stream(1);
  fill_queue(*stream);
  auto samples = ramp(RAW_CHUNK_FRAMES);
  std::optional<std::string> result;
  std::thread producer([&] {
      result = stream->push_source_audio(samples.data(), samples.size(), SFG_SHORT);
    });
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  auto start = std::chrono::steady_clock::now();
  stream->request_shutdown();
  producer.join();
  EXPECT_LT(elapsed_ms(start), 500.0);
  EXPECT_FALSE(result.has_value());
}

/**
 * Test that a file source queues all of a file's audio, even when its sink falls behind and
 * the queue fills.
 */
TEST_F(AudioStreamTest, SndFileSourceKeepsAudioWhenQueueFull)
{
  const int samplerate = 48000;
  const int channels = 2;
  const int frames = 240;  // 5 ms chunks: the second of audio takes twice the queue's room
  createTestAudioFile(test_audio_file_, samplerate, channels);
  auto source = std::make_unique<SndFileSource>(test_audio_file_);
  ASSERT_FALSE(source->open().has_value());
  auto stream = std::make_unique<AudioStream>(std::move(source), nullptr, "full queue test",
      frames);
  stream->start();

  // Nothing is read until the queue has filled
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  EXPECT_EQ(stream->queue_room(), 0u);

  std::size_t samples = 0;
  std::vector<uint8_t> chunk;
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    if (stream->pop_chunk(chunk)) {
      samples += chunk.size() / FLOAT_BYTES;
    } else if (stream->source_done()) {
      break;
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  while (stream->pop_chunk(chunk)) {
    samples += chunk.size() / FLOAT_BYTES;
  }
  EXPECT_TRUE(stream->source_done());
  EXPECT_EQ(samples, static_cast<std::size_t>(samplerate * channels));
  // Played to the end: no error
  EXPECT_FALSE(stream->error().has_value()) << *stream->error();
  stream->shutdown();
}

/**
 * Test that a stream whose source fails reports why, which audio2_play_node gives as the result
 * of a play goal.
 */
TEST_F(AudioStreamTest, StreamReportsSourceError)
{
  auto stream = std::make_unique<AudioStream>(
    std::make_unique<SndFileSource>("/nonexistent/file.wav"), nullptr, "source error test", 100);
  ASSERT_FALSE(stream->start().has_value());
  ASSERT_TRUE(wait_for([&] {return stream->source_done();}));
  auto error = stream->error();
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("Cannot open file </nonexistent/file.wav>"), std::string::npos) << *error;
  stream->shutdown();
}

/**
 * Test that a stream keeps its first error, and none reported once it is stopping, since
 * stopping a stream partway can make its source or sink fail.
 */
TEST_F(AudioStreamTest, StreamKeepsFirstErrorBeforeStop)
{
  AudioStream stream(nullptr, nullptr, "error order test");
  EXPECT_FALSE(stream.error().has_value());
  stream.report_error("first");
  stream.report_error("second");
  EXPECT_EQ(stream.error(), std::optional<std::string>("first"));

  AudioStream stopped(nullptr, nullptr, "stopped error test");
  stopped.request_shutdown();
  stopped.report_error("after stop");
  EXPECT_FALSE(stopped.error().has_value());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
