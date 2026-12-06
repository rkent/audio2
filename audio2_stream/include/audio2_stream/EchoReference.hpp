#ifndef AUDIO2_STREAM_ECHOREFERENCE_HPP
#define AUDIO2_STREAM_ECHOREFERENCE_HPP

// The speaker signal ("reference") for acoustic echo cancellation.
//
// Playback streams each add the audio they write to the device into one EchoReference, stamped
// with the time it will be heard; several streams playing at once sum, as the device mixes them.
// The capture side reads back the reference for the time its microphone audio was recorded and
// gives both to an EchoCanceller. Reference audio is mono, at the capture samplerate.
//
// Times are std::chrono::steady_clock times, so the playback and capture sides must run in one
// process (audio2_node).

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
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
  void read(int64_t start, float * out, std::size_t frames);

private:
  const int samplerate_;
  const Clock::time_point epoch_;
  std::mutex mutex_;
  // Ring of samples; slot i holds the sample whose index is stamps_[i], or nothing (any other
  // sample, including one already read) if the stamp differs.
  std::vector<float> samples_;
  std::vector<int64_t> stamps_;
};

// Places consecutive chunks of a stream's audio in the reference timeline. A stream's audio is
// continuous, but the measured time of each chunk is not: it jitters with thread scheduling, and
// the device's delay readings can be off by tens of milliseconds for a second at a time. Moving
// the reference with those readings would undo what the echo canceller has learned, so chunks are
// placed one after another, and the measured times only steer that slowly:
//  - the offset of measured from placed times is averaged over SMOOTHING_S seconds;
//  - while that average is more than DEADBAND_MS off, the placement moves by one sample per
//    chunk toward it, following clock drift between the device and the system clock (up to 100
//    samples a second with 10 ms chunks) too gradually for the canceller to be disturbed;
//  - a measured time JUMP_MS or more off is a real break (an underrun, a stalled device), and
//    placement restarts there.
class AUDIO2_STREAM_PUBLIC EchoReferenceCursor
{
public:
  static constexpr int JUMP_MS = 100;
  static constexpr double SMOOTHING_S = 5.0;
  static constexpr int DEADBAND_MS = 5;

  // Index at which to place a chunk of frames samples (at samplerate) measured at target. Sets
  // reanchored when the chunk does not follow on from the previous one.
  int64_t place(int64_t target, std::size_t frames, int samplerate, bool & reanchored);
  void reset()
  {
    next_.reset();
    offset_ = 0.0;
    jump_ = 0;
  }
  // After a placement that set reanchored: how far, in samples, the measured time was from
  // where the chunk would have followed on; 0 for the first placement
  int64_t last_jump() const {return jump_;}

private:
  std::optional<int64_t> next_;
  int64_t jump_ = 0;
  // Average of measured minus placed position, in samples
  double offset_ = 0.0;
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

private:
  std::shared_ptr<EchoReference> reference_;
  SpeexResamplerState_ * resampler_ = nullptr;
  int resampler_rate_ = 0;
  EchoReferenceCursor cursor_;
  std::vector<float> mono_;
  std::vector<float> resampled_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM_ECHOREFERENCE_HPP
