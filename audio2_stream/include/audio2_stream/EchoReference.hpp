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

#ifndef AUDIO2_STREAM__ECHOREFERENCE_HPP_
#define AUDIO2_STREAM__ECHOREFERENCE_HPP_

// The speaker signal ("reference") for acoustic echo cancellation.
//
// Playback streams each add the audio they write to the device into one EchoReference, stamped
// with the time it will be heard; several streams playing at once sum, as the device mixes them.
// The capture side reads back the reference for the time its microphone audio was recorded and
// gives both to an EchoCanceller. Reference audio is mono, at the capture samplerate.
//
// Times are std::chrono::steady_clock times, so the playback and capture sides must run in one
// process (audio2_node).
//
// add() and read() take no lock: the playback and capture threads that call them are delivering
// audio, so each ring slot is one atomic word, updated with compare-and-swap.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "audio2_stream/visibility_control.hpp"

// SpeexDSP's resampler, declared as in <speex/speex_resampler.h>
struct SpeexResamplerState_;

namespace audio2_stream
{

class AUDIO2_STREAM_PUBLIC EchoReference
{
public:
  using Clock = std::chrono::steady_clock;

  // samplerate: the rate reference audio is kept at (the capture samplerate).
  // seconds: how much audio is kept, at least the longest time between a playback stream
  // adding audio and the capture side reading it.
  explicit EchoReference(int samplerate, double seconds = 2.0);

  int samplerate() const {return samplerate_;}

  // Index of the reference sample heard at time t
  int64_t index_at(Clock::time_point t) const;

  // Add frames mono samples into the reference, starting at sample index start. Audio already
  // there for the same samples (from another stream) is summed with it.
  void add(int64_t start, const float * mono, std::size_t frames);

  // Copy frames reference samples starting at index start to out, then forget them. Samples that
  // no stream played are zero.
  //
  // Any number of threads may add() at once, with one thread reading. A sample added after it was
  // read is lost, as it would be had it been added later still.
  void read(int64_t start, float * out, std::size_t frames);

private:
  const int samplerate_;
  const Clock::time_point epoch_;
  // Ring of samples. A slot packs a stamp (the low 32 bits of a sample index) with the sample
  // (a float's bits), so both change together: the slot holds that sample if the stamp is the
  // sample's index, and nothing otherwise. An empty slot is stamped with the index one ring
  // earlier, which no sample to come has. 32-bit stamps wrap every 24.8 hours at 48 kHz, but a
  // wrapped stamp matches only if its slot went untouched for many wraps, since a ring size like
  // 96000 does not divide 2^32.
  // (An array, not a std::vector: MSVC cannot construct a vector of atomics.)
  const std::size_t size_;
  std::unique_ptr<std::atomic<uint64_t>[]> slots_;
  static_assert(std::atomic<uint64_t>::is_always_lock_free,
    "EchoReference needs lock-free 64-bit atomics");
};

// Places consecutive chunks of a stream's audio in the reference timeline. A stream's audio is
// continuous, but the measured time of each chunk is not: it jitters with thread scheduling, and
// the device's delay readings can be off by tens of milliseconds for a second at a time. The echo
// canceller, though, needs the reference to hold still against the microphone: one moving a
// tenth of a millisecond a second (a sample per chunk is ten times that) costs it most of its
// cancellation, and a step makes it adapt again. Its filter tail tolerates a fixed offset of tens
// of milliseconds instead, so chunks are placed one after another, and the measured times move
// that placement only when it is more than DEADBAND_MS off. (Played audio is placed early, not
// late, by more than that: ALSA's delay leaves out a card's output latency, about 40 ms for a
// USB card, and a backend without a delay places it when it is written. So the echo still comes
// after the reference.)
//  - placement starts at the first chunk's measured time, which is off by that chunk's jitter.
//    For SETTLE_S seconds it is not moved; then, if the median offset of measured from placed
//    times over that time is more than DEADBAND_MS, the first chunk's time was wrong, as a
//    playback device's is (its delay reading does not count the time until it starts playing:
//    about 33 ms with ALSA, 37 ms with PipeWire), and placement moves there at once, so that
//    the canceller adapts again once. A smaller median, jitter, is left alone;
//  - after that, the offset of measured from placed times is averaged over SMOOTHING_S seconds,
//    and once that average is more than DEADBAND_MS off, the placement moves by one sample per
//    chunk until it is within it again. That follows clock drift between the device and the
//    system clock (a sample at a time, at the drift's own rate once the deadband is reached:
//    100 ppm is 20 ms in 200 s), and leaves alone the excursions of delay readings;
//  - a measured time JUMP_MS or more off is a real break (an underrun, a stalled device), and
//    placement restarts there. A device that moves its position a whole period at a time, such
//    as ALSA's dsnoop and dmix, can read a period off; with a period of JUMP_MS or more, a break
//    is JUMP_PERIODS periods instead (see set_device_period()).
class AUDIO2_STREAM_PUBLIC EchoReferenceCursor
{
public:
  static constexpr int JUMP_MS = 100;
  // A break, in periods of the device, when that is more than JUMP_MS: the readings are up to a
  // period off, and a little more as capture starts, with the buffer still filling
  static constexpr double JUMP_PERIODS = 2.0;
  static constexpr double SMOOTHING_S = 5.0;
  // How long placement waits before it is first moved. Until then a playback device's placement
  // is off by the time until it starts playing, tens of milliseconds early, and the reference can
  // be read before it is written, so this is short: the median still ignores an excursion over
  // less than half of it.
  static constexpr double SETTLE_S = 1.0;
  // How far placement may be off before it is moved. A delay reading 22 ms off for a second
  // moves the average about 4 ms, and jitter leaves the settled placement up to about 5 ms off;
  // the rest is clock drift, which the deadband lets build up, unfollowed, for minutes.
  static constexpr int DEADBAND_MS = 20;

  // Index at which to place a chunk of frames samples (at samplerate) measured at target. Sets
  // reanchored when the chunk does not follow on from the previous one.
  int64_t place(int64_t target, std::size_t frames, int samplerate, bool & reanchored);
  // The device's period, in seconds (0 for unknown), which the measured times can be off by.
  // Kept by reset().
  void set_device_period(double seconds) {device_period_s_ = seconds;}
  // The smallest jump, in samples at samplerate, that place() takes for a break
  int64_t jump_frames(int samplerate) const;
  void reset()
  {
    next_.reset();
    offset_ = 0.0;
    jump_ = 0;
    settle_offsets_.clear();
    settle_frames_ = 0;
    settled_ = false;
  }
  // After a placement that set reanchored: how far, in samples, the measured time was from
  // where the chunk would have followed on; 0 for the first placement
  int64_t last_jump() const {return jump_;}

private:
  std::optional<int64_t> next_;
  double device_period_s_ = 0.0;
  int64_t jump_ = 0;
  // Average of measured minus placed position, in samples
  double offset_ = 0.0;
  // While settling after an anchor: measured minus placed position of each chunk, and the
  // frames placed
  std::vector<int64_t> settle_offsets_;
  std::size_t settle_frames_ = 0;
  bool settled_ = false;
};

// One playback stream's input to an EchoReference: downmixes the stream's audio to mono and
// resamples it to the reference samplerate. Not thread safe; one per stream.
class AUDIO2_STREAM_PUBLIC EchoReferenceTap
{
public:
  explicit EchoReferenceTap(std::shared_ptr<EchoReference> reference);
  ~EchoReferenceTap();
  EchoReferenceTap(const EchoReferenceTap &) = delete;
  EchoReferenceTap & operator=(const EchoReferenceTap &) = delete;

  // Add frames frames of interleaved float audio at samplerate with channels channels, whose
  // first frame is heard at play_time.
  void add(
    const float * interleaved, std::size_t frames, int channels, int samplerate,
    EchoReference::Clock::time_point play_time);
  // The playback device's period, in seconds (see EchoReferenceCursor::set_device_period())
  void set_device_period(double seconds) {cursor_.set_device_period(seconds);}

private:
  std::shared_ptr<EchoReference> reference_;
  SpeexResamplerState_ * resampler_ = nullptr;
  int resampler_rate_ = 0;
  EchoReferenceCursor cursor_;
  std::vector<float> mono_;
  std::vector<float> resampled_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__ECHOREFERENCE_HPP_
