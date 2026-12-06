// Tests of EchoReference, EchoReferenceCursor and EchoReferenceTap

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "audio2_stream/EchoReference.hpp"

using audio2_stream::EchoReference;
using audio2_stream::EchoReferenceCursor;
using audio2_stream::EchoReferenceTap;
using Clock = EchoReference::Clock;

namespace
{

std::vector<float> read_back(EchoReference & reference, int64_t start, std::size_t frames)
{
  std::vector<float> out(frames, -1.0f);
  reference.read(start, out.data(), frames);
  return out;
}

Clock::duration seconds(double s)
{
  return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
}

}  // namespace

TEST(EchoReference, ReadsBackWhatWasAdded)
{
  EchoReference reference(1000, 1.0);
  std::vector<float> chunk{0.1f, 0.2f, 0.3f};
  reference.add(100, chunk.data(), chunk.size());
  EXPECT_EQ(read_back(reference, 99, 5), (std::vector<float>{0.0f, 0.1f, 0.2f, 0.3f, 0.0f}));
}

TEST(EchoReference, ReadForgetsSamples)
{
  EchoReference reference(1000, 1.0);
  std::vector<float> chunk{0.5f, 0.5f};
  reference.add(10, chunk.data(), chunk.size());
  read_back(reference, 10, 2);
  EXPECT_EQ(read_back(reference, 10, 2), (std::vector<float>{0.0f, 0.0f}));
}

TEST(EchoReference, SumsStreams)
{
  EchoReference reference(1000, 1.0);
  std::vector<float> a{0.25f, 0.25f, 0.25f};
  std::vector<float> b{0.5f, 0.5f};
  reference.add(0, a.data(), a.size());
  reference.add(1, b.data(), b.size());
  EXPECT_EQ(read_back(reference, 0, 3), (std::vector<float>{0.25f, 0.75f, 0.75f}));
}

TEST(EchoReference, OldSamplesDoNotReappearAfterWrap)
{
  EchoReference reference(1000, 1.0);  // 1000 samples
  std::vector<float> chunk{0.5f};
  reference.add(5, chunk.data(), chunk.size());
  // Same ring slot, a ring later: never added
  EXPECT_EQ(read_back(reference, 1005, 1), (std::vector<float>{0.0f}));
  // A newer sample in the slot replaces the old one rather than summing with it
  reference.add(1005, chunk.data(), chunk.size());
  EXPECT_EQ(read_back(reference, 1005, 1), (std::vector<float>{0.5f}));
}

TEST(EchoReference, IndexFollowsTime)
{
  EchoReference reference(48000);
  const auto t = Clock::now();
  EXPECT_NEAR(reference.index_at(t + seconds(0.5)) - reference.index_at(t), 24000, 1);
}

TEST(EchoReferenceCursor, FollowsOnAndReanchorsOnlyOnJumps)
{
  EchoReferenceCursor cursor;
  bool reanchored = false;
  EXPECT_EQ(cursor.place(1000, 480, 48000, reanchored), 1000);
  EXPECT_TRUE(reanchored);
  EXPECT_EQ(cursor.last_jump(), 0);
  // Measured 30 ms late: still follows on
  EXPECT_EQ(cursor.place(1480 + 1440, 480, 48000, reanchored), 1480);
  EXPECT_FALSE(reanchored);
  // 125 ms off: a real break
  EXPECT_EQ(cursor.place(1960 + 6000, 480, 48000, reanchored), 1960 + 6000);
  EXPECT_TRUE(reanchored);
  EXPECT_EQ(cursor.last_jump(), 6000);
}

namespace
{
constexpr int RATE = 48000;
constexpr int CHUNK = 480;  // 10 ms
}  // namespace

// Jitter, and a delay reading off by 22 ms for a second (as seen with PipeWire), must not move
// the placement at all: moving it would undo what the echo canceller has learned
TEST(EchoReferenceCursor, IgnoresJitterAndExcursions)
{
  EchoReferenceCursor cursor;
  std::mt19937 rng(1);
  std::uniform_int_distribution<int> jitter(-RATE * 5 / 1000, RATE * 5 / 1000);
  const int64_t base = 100000;
  int64_t first = 0;
  for (int i = 0; i < 3000; ++i) {  // 30 s
    int64_t measured = base + static_cast<int64_t>(i) * CHUNK + jitter(rng);
    if (i >= 500 && i < 600) {  // 5 to 6 s
      measured += RATE * 22 / 1000;
    }
    bool reanchored = false;
    const int64_t start = cursor.place(measured, CHUNK, RATE, reanchored);
    if (i == 0) {
      first = start;  // Anchored at the first chunk's measured time, jitter and all
    }
    ASSERT_EQ(start, first + static_cast<int64_t>(i) * CHUNK) << "chunk " << i;
    ASSERT_EQ(reanchored, i == 0) << "chunk " << i;
  }
}

// Clock drift between the device and the system clock is followed one sample at a time
TEST(EchoReferenceCursor, FollowsDriftGradually)
{
  EchoReferenceCursor cursor;
  const double drift = 500e-6;
  int64_t previous = 0;
  int64_t start = 0;
  int64_t measured = 0;
  for (int i = 0; i < 12000; ++i) {  // 2 minutes
    measured = static_cast<int64_t>(static_cast<double>(i) * CHUNK * (1.0 + drift));
    bool reanchored = false;
    start = cursor.place(measured, CHUNK, RATE, reanchored);
    ASSERT_EQ(reanchored, i == 0) << "chunk " << i;
    if (i > 0) {
      const int64_t step = start - previous;
      ASSERT_TRUE(step == CHUNK || step == CHUNK + 1) << "chunk " << i << " step " << step;
    }
    previous = start;
  }
  // 60 ms of drift, followed to within the deadband (and the averaging's lag)
  EXPECT_NEAR(static_cast<double>(start), static_cast<double>(measured),
    RATE * (EchoReferenceCursor::DEADBAND_MS + 4) / 1000.0);
}

TEST(EchoReferenceTap, DownmixesAtPlayTime)
{
  auto reference = std::make_shared<EchoReference>(1000);
  EchoReferenceTap tap(reference);
  const auto play_time = Clock::now() + seconds(0.1);
  std::vector<float> stereo{0.2f, 0.4f, 1.0f, 0.0f};  // two frames
  tap.add(stereo.data(), 2, 2, 1000, play_time);
  const int64_t start = reference->index_at(play_time);
  auto out = read_back(*reference, start, 2);
  EXPECT_FLOAT_EQ(out[0], 0.3f);
  EXPECT_FLOAT_EQ(out[1], 0.5f);
}

TEST(EchoReferenceTap, JitteredChunksStayContiguous)
{
  auto reference = std::make_shared<EchoReference>(1000);
  EchoReferenceTap tap(reference);
  const auto t0 = Clock::now() + seconds(0.1);
  std::vector<float> ones(10, 1.0f);
  tap.add(ones.data(), 10, 1, 1000, t0);
  // 10 ms of audio, measured 5 ms late: placed right after the first chunk
  tap.add(ones.data(), 10, 1, 1000, t0 + seconds(0.015));
  const int64_t start = reference->index_at(t0);
  auto out = read_back(*reference, start, 22);
  for (int i = 0; i < 20; ++i) {
    EXPECT_FLOAT_EQ(out[i], 1.0f) << "sample " << i;
  }
  EXPECT_FLOAT_EQ(out[20], 0.0f);
}

TEST(EchoReferenceTap, GapStartsNewRun)
{
  auto reference = std::make_shared<EchoReference>(1000);
  EchoReferenceTap tap(reference);
  const auto t0 = Clock::now() + seconds(0.1);
  std::vector<float> ones(10, 1.0f);
  tap.add(ones.data(), 10, 1, 1000, t0);
  // A 300 ms gap: longer than EchoReferenceCursor::JUMP_MS
  tap.add(ones.data(), 10, 1, 1000, t0 + seconds(0.3));
  const int64_t start = reference->index_at(t0);
  auto out = read_back(*reference, start, 310);
  EXPECT_FLOAT_EQ(out[15], 0.0f);
  const int64_t second = reference->index_at(t0 + seconds(0.3)) - start;
  ASSERT_GE(second, 295);
  ASSERT_LE(second, 300);
  EXPECT_FLOAT_EQ(out[second], 1.0f);
}

TEST(EchoReferenceTap, ResamplesToReferenceRate)
{
  auto reference = std::make_shared<EchoReference>(48000);
  EchoReferenceTap tap(reference);
  const auto t0 = Clock::now() + seconds(0.1);
  // 200 ms of a constant at 22050 Hz, in 10 ms chunks
  constexpr int chunk = 2205 / 10;
  std::vector<float> data(chunk, 0.5f);
  for (int i = 0; i < 20; ++i) {
    tap.add(data.data(), chunk, 1, 22050, t0 + seconds(i * chunk / 22050.0));
  }
  const int64_t start = reference->index_at(t0) - 1000;
  auto out = read_back(*reference, start, 12000);
  std::size_t nonzero = 0;
  for (float v : out) {
    if (std::fabs(v) > 1e-6f) {
      ++nonzero;
    }
  }
  // 20 chunks of 220 frames at 22050 Hz is 9578 frames at 48000 Hz, less the resampler's
  // start-up
  EXPECT_NEAR(static_cast<double>(nonzero), 9578.0, 100.0);
  // Past the resampler's start-up, the constant comes through
  EXPECT_NEAR(out[1000 + 4800], 0.5f, 0.02f);
}
