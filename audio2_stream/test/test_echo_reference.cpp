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

// Tests of EchoReference, EchoReferenceCursor and EchoReferenceTap

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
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

TEST(EchoReference, ConcurrentStreamsSumWithoutLoss)
{
  // Several streams add the same samples at once, each in many small chunks, as playback threads
  // do, while a reader takes the samples all of them have added. No stream's addition is lost.
  constexpr int STREAMS = 4;
  constexpr int64_t RING = 4800;
  constexpr int64_t TOTAL = 20 * RING;  // many times around the ring
  constexpr std::size_t CHUNK = 64;
  EchoReference reference(48000, 0.1);  // RING samples
  std::atomic<int64_t> read_to{0};
  std::atomic<int64_t> done[STREAMS];
  for (auto & d : done) {
    d.store(0);
  }
  std::vector<std::thread> writers;
  for (int s = 0; s < STREAMS; ++s) {
    writers.emplace_back([&, s] {
        const std::vector<float> chunk(CHUNK, 1.0f);
        for (int64_t start = 0; start < TOTAL; start += CHUNK) {
          // Do not overwrite samples the reader has yet to take
          while (start + static_cast<int64_t>(CHUNK) > read_to.load() + RING) {
            std::this_thread::yield();
          }
          reference.add(start, chunk.data(), CHUNK);
          done[s].store(start + CHUNK, std::memory_order_release);
        }
      });
  }
  int64_t complete = 0;  // samples read holding every stream's audio
  std::vector<float> out(CHUNK);
  for (int64_t start = 0; start < TOTAL; start += CHUNK) {
    // Wait for the slowest stream
    for (;; ) {
      int64_t slowest = TOTAL;
      for (auto & d : done) {
        slowest = std::min(slowest, d.load(std::memory_order_acquire));
      }
      if (slowest >= start + static_cast<int64_t>(CHUNK)) {
        break;
      }
      std::this_thread::yield();
    }
    reference.read(start, out.data(), CHUNK);
    complete += std::count(out.begin(), out.end(), static_cast<float>(STREAMS));
    read_to.store(start + static_cast<int64_t>(CHUNK));
  }
  for (auto & w : writers) {
    w.join();
  }
  EXPECT_EQ(complete, TOTAL);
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

TEST(EchoReferenceCursor, ToleratesAPeriodOfALargePeriodDevice)
{
  // A dsnoop with its default 6000-frame (125 ms) period reads its delay up to a period off
  EchoReferenceCursor cursor;
  EXPECT_EQ(cursor.jump_frames(48000), 4800);
  cursor.set_device_period(0.125);
  EXPECT_EQ(cursor.jump_frames(48000), 12000);
  bool reanchored = false;
  EXPECT_EQ(cursor.place(1000, 6000, 48000, reanchored), 1000);
  // Measured a period early: follows on
  EXPECT_EQ(cursor.place(7000 - 6000, 6000, 48000, reanchored), 7000);
  EXPECT_FALSE(reanchored);
  // Kept by reset(); two periods off is a break
  cursor.reset();
  EXPECT_EQ(cursor.jump_frames(48000), 12000);
  EXPECT_EQ(cursor.place(1000, 6000, 48000, reanchored), 1000);
  EXPECT_EQ(cursor.place(7000 + 12000, 6000, 48000, reanchored), 7000 + 12000);
  EXPECT_TRUE(reanchored);
  // A short period leaves JUMP_MS
  cursor.set_device_period(1024.0 / 48000);
  EXPECT_EQ(cursor.jump_frames(48000), 4800);
}

namespace
{
constexpr int RATE = 48000;
constexpr int CHUNK = 480;  // 10 ms


// Scheduling jitter, uniform within +-5 ms. Not std::uniform_int_distribution, whose numbers
// differ between standard libraries: the tests must see the same jitter everywhere.
class Jitter
{
public:
  explicit Jitter(uint64_t seed)
  : state_(seed) {}
  int operator()()
  {
    // SplitMix64
    uint64_t z = (state_ += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    z ^= z >> 31;
    return static_cast<int>(z % (2 * MAX + 1)) - MAX;
  }
  static constexpr int MAX = RATE * 5 / 1000;

private:
  uint64_t state_;
};

// Places 30 s of chunks measured with jitter, the first chunk's jitter being first_jitter, and
// with a delay reading 22 ms off (as seen with PipeWire) from each excursion's start for 1 s.
// Returns each chunk's placement less where it belongs (the jitter-free measured time).
std::vector<int64_t> place_chunks(
  uint64_t seed, int first_jitter, const std::vector<double> & excursions_s)
{
  EchoReferenceCursor cursor;
  Jitter jitter(seed);
  const int64_t base = 100000;
  std::vector<int64_t> errors;
  for (int i = 0; i < 3000; ++i) {
    const int64_t belongs = base + static_cast<int64_t>(i) * CHUNK;
    int64_t measured = belongs + (i == 0 ? first_jitter : jitter());
    for (double excursion : excursions_s) {
      const int from = static_cast<int>(excursion * RATE / CHUNK);
      if (i >= from && i < from + RATE / CHUNK) {
        measured += RATE * 22 / 1000;
      }
    }
    bool reanchored = false;
    errors.push_back(cursor.place(measured, CHUNK, RATE, reanchored) - belongs);
    EXPECT_EQ(reanchored, i == 0) << "chunk " << i;
  }
  return errors;
}

constexpr int FIRST_JITTERS[] = {-Jitter::MAX, -Jitter::MAX / 2, 0, Jitter::MAX / 2, Jitter::MAX};
constexpr int SETTLING_CHUNKS =
  static_cast<int>(EchoReferenceCursor::SETTLE_S * RATE / CHUNK);
}  // namespace

// Placement starts at the first chunk's measured time, jitter and all, and stays there: the
// first chunk's jitter is well inside the deadband, and moving it out would make the echo
// canceller adapt again for nothing.
TEST(EchoReferenceCursor, KeepsTheFirstChunksJitter)
{
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    for (int first_jitter : FIRST_JITTERS) {
      SCOPED_TRACE("seed " + std::to_string(seed) + ", first jitter " +
        std::to_string(first_jitter));
      const auto errors = place_chunks(seed, first_jitter, {});
      for (size_t i = 1; i < errors.size(); ++i) {
        ASSERT_EQ(errors[i], first_jitter) << "chunk " << i;
      }
    }
  }
}

// A playback device's first chunk is measured as much as 37 ms early (its delay reading does not
// count the time until it starts playing), every later chunk being right. Placement
// stays at the first chunk while settling, then moves there in one step, not a sample per
// chunk, and stays.
TEST(EchoReferenceCursor, MovesAtOnceWhenTheFirstChunkIsFarOff)
{
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    for (int first_error : {-1794, 1794, -RATE * 25 / 1000}) {
      SCOPED_TRACE("seed " + std::to_string(seed) + ", first chunk off by " +
        std::to_string(first_error));
      const auto errors = place_chunks(seed, first_error, {});
      for (int i = 1; i < SETTLING_CHUNKS; ++i) {
        ASSERT_EQ(errors[i], first_error) << "chunk " << i;
      }
      const size_t settled = SETTLING_CHUNKS + 1;
      EXPECT_LE(std::llabs(errors[settled]), RATE / 1000);
      for (size_t i = settled + 1; i < errors.size(); ++i) {
        ASSERT_EQ(errors[i], errors[settled]) << "chunk " << i;
      }
    }
  }
}

// A first chunk off by less than the deadband is left there: the echo canceller's filter tail
// absorbs it
TEST(EchoReferenceCursor, LeavesAFirstChunkInsideTheDeadband)
{
  for (int first_error : {-RATE * 15 / 1000, RATE * 15 / 1000}) {
    SCOPED_TRACE("first chunk off by " + std::to_string(first_error));
    const auto errors = place_chunks(3, first_error, {});
    for (size_t i = 1; i < errors.size(); ++i) {
      ASSERT_EQ(errors[i], first_error) << "chunk " << i;
    }
  }
}

// Once placement has settled, jitter and a delay reading off by 22 ms for a second must not move
// it at all: moving it would undo what the echo canceller has learned. Neither does an
// excursion while settling move it far.
TEST(EchoReferenceCursor, IgnoresJitterAndExcursions)
{
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    for (int first_jitter : FIRST_JITTERS) {
      // An excursion over less than half of settling (from 0.6 s), or none
      for (double settling_excursion_s : {-1.0, 0.6}) {
        SCOPED_TRACE("seed " + std::to_string(seed) + ", first jitter " +
          std::to_string(first_jitter) + ", excursion while settling at " +
          std::to_string(settling_excursion_s) + " s");
        std::vector<double> excursions{15.0, 25.0};
        if (settling_excursion_s >= 0.0) {
          excursions.push_back(settling_excursion_s);
        }
        const auto errors = place_chunks(seed, first_jitter, excursions);
        // Settled and corrected by 10 s
        const int settled = 1000;
        for (size_t i = settled + 1; i < errors.size(); ++i) {
          ASSERT_EQ(errors[i], errors[settled]) << "chunk " << i;
        }
        // Left at the first chunk's jitter, which an excursion while settling does not move
        EXPECT_EQ(errors.back(), first_jitter);
      }
    }
  }
}

// An excursion over all of settling (as a delay reading 22 ms off for the first second) moves
// placement there, past the deadband, once. Then the average takes the placement as 22 ms off,
// and moves it back a sample at a time, only to the edge of the deadband.
TEST(EchoReferenceCursor, AnExcursionOverSettlingIsUndoneToTheDeadband)
{
  for (uint64_t seed = 1; seed <= 10; ++seed) {
    SCOPED_TRACE("seed " + std::to_string(seed));
    const auto errors = place_chunks(seed, 0, {0.0});
    EXPECT_GT(errors[SETTLING_CHUNKS + 1], RATE * EchoReferenceCursor::DEADBAND_MS / 1000);
    EXPECT_LE(std::llabs(errors.back()), RATE * (EchoReferenceCursor::DEADBAND_MS + 1) / 1000);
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
