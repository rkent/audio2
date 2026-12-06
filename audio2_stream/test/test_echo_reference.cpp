// Tests of EchoReference, EchoReferenceCursor and EchoReferenceTap

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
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

TEST(EchoReferenceCursor, KeepsChunksContiguousWithinTolerance)
{
  EchoReferenceCursor cursor;
  bool reanchored = false;
  EXPECT_EQ(cursor.place(1000, 100, 20, reanchored), 1000);
  EXPECT_TRUE(reanchored);
  // Measured 10 samples late: still follows on
  EXPECT_EQ(cursor.place(1110, 100, 20, reanchored), 1100);
  EXPECT_FALSE(reanchored);
  // Far off: a new run
  EXPECT_EQ(cursor.place(5000, 100, 20, reanchored), 5000);
  EXPECT_TRUE(reanchored);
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
  tap.add(ones.data(), 10, 1, 1000, t0 + seconds(0.1));
  const int64_t start = reference->index_at(t0);
  auto out = read_back(*reference, start, 110);
  EXPECT_FLOAT_EQ(out[15], 0.0f);
  const int64_t second = reference->index_at(t0 + seconds(0.1)) - start;
  ASSERT_GE(second, 95);
  ASSERT_LE(second, 100);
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
