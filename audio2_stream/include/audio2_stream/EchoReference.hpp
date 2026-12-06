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

// Keeps consecutive chunks of audio contiguous in the reference timeline. A chunk's measured
// time jitters (thread scheduling, device delay readings); consecutive chunks are placed one
// after the other unless the measured time moves further than tolerance from that, as after a
// gap or an underrun.
class AUDIO2_STREAM_PUBLIC EchoReferenceCursor
{
public:
  // Index at which to place a chunk of frames samples measured at target. Sets reanchored when
  // the chunk does not follow on from the previous one.
  int64_t place(int64_t target, std::size_t frames, int64_t tolerance, bool & reanchored);
  void reset() {next_.reset();}

private:
  std::optional<int64_t> next_;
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

  // Chunks this far (in milliseconds) from where the previous chunk ended start a new run
  static constexpr int REANCHOR_MS = 20;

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
