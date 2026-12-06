#include "audio2_stream/EchoReference.hpp"

#include <speex/speex_resampler.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace audio2_stream
{

namespace
{
// Speex resampler quality, 0 (fastest) to 10 (best). The reference only needs to be close
// enough for the echo canceller's adaptive filter.
constexpr int RESAMPLER_QUALITY = 3;
constexpr int64_t NO_SAMPLE = -1;
}  // namespace

EchoReference::EchoReference(int samplerate, double seconds)
: samplerate_(samplerate),
  epoch_(Clock::now())
{
  if (samplerate <= 0) {
    throw std::invalid_argument("EchoReference samplerate must be positive");
  }
  const auto size = static_cast<std::size_t>(std::max(1.0, std::ceil(seconds * samplerate)));
  samples_.assign(size, 0.0f);
  stamps_.assign(size, NO_SAMPLE);
}

int64_t EchoReference::index_at(Clock::time_point t) const
{
  const std::chrono::duration<double> since = t - epoch_;
  return static_cast<int64_t>(std::floor(since.count() * samplerate_));
}

void EchoReference::add(int64_t start, const float * mono, std::size_t frames)
{
  const auto size = static_cast<int64_t>(samples_.size());
  // Only the last ring's worth of a longer chunk can be kept
  if (static_cast<int64_t>(frames) > size) {
    mono += frames - size;
    start += static_cast<int64_t>(frames) - size;
    frames = static_cast<std::size_t>(size);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < frames; ++i) {
    const int64_t index = start + static_cast<int64_t>(i);
    if (index < 0) {
      continue;
    }
    const auto slot = static_cast<std::size_t>(index % size);
    if (stamps_[slot] != index) {
      stamps_[slot] = index;
      samples_[slot] = 0.0f;
    }
    samples_[slot] += mono[i];
  }
}

void EchoReference::read(int64_t start, float * out, std::size_t frames)
{
  const auto size = static_cast<int64_t>(samples_.size());
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < frames; ++i) {
    const int64_t index = start + static_cast<int64_t>(i);
    if (index < 0) {
      out[i] = 0.0f;
      continue;
    }
    const auto slot = static_cast<std::size_t>(index % size);
    if (stamps_[slot] == index) {
      out[i] = samples_[slot];
      stamps_[slot] = NO_SAMPLE;
    } else {
      out[i] = 0.0f;
    }
  }
}

int64_t EchoReferenceCursor::place(
  int64_t target, std::size_t frames, int64_t tolerance,
  bool & reanchored)
{
  reanchored = !next_ || std::llabs(target - *next_) > tolerance;
  if (reanchored) {
    next_ = target;
  }
  const int64_t start = *next_;
  *next_ += static_cast<int64_t>(frames);
  return start;
}

EchoReferenceTap::EchoReferenceTap(std::shared_ptr<EchoReference> reference)
: reference_(std::move(reference))
{
}

EchoReferenceTap::~EchoReferenceTap()
{
  if (resampler_) {
    speex_resampler_destroy(resampler_);
  }
}

void EchoReferenceTap::add(
  const float * interleaved, std::size_t frames, int channels, int samplerate,
  EchoReference::Clock::time_point play_time)
{
  if (!reference_ || frames == 0 || channels <= 0 || samplerate <= 0) {
    return;
  }
  const int out_rate = reference_->samplerate();

  // Downmix to mono
  mono_.resize(frames);
  const float scale = 1.0f / static_cast<float>(channels);
  for (std::size_t f = 0; f < frames; ++f) {
    float sum = 0.0f;
    for (int c = 0; c < channels; ++c) {
      sum += interleaved[f * channels + c];
    }
    mono_[f] = sum * scale;
  }

  if (samplerate != out_rate && samplerate != resampler_rate_) {
    if (resampler_) {
      speex_resampler_destroy(resampler_);
      resampler_ = nullptr;
    }
    int err = 0;
    resampler_ = speex_resampler_init(1, static_cast<spx_uint32_t>(samplerate),
        static_cast<spx_uint32_t>(out_rate), RESAMPLER_QUALITY, &err);
    if (!resampler_) {
      throw std::runtime_error(std::string("Cannot create echo reference resampler: ") +
              speex_resampler_strerror(err));
    }
    resampler_rate_ = samplerate;
    cursor_.reset();
  }

  const float * out = mono_.data();
  std::size_t out_frames = frames;
  int latency = 0;
  if (samplerate != out_rate) {
    resampled_.resize(frames * out_rate / samplerate + 64);
    spx_uint32_t in_len = static_cast<spx_uint32_t>(frames);
    spx_uint32_t out_len = static_cast<spx_uint32_t>(resampled_.size());
    speex_resampler_process_float(resampler_, 0, mono_.data(), &in_len, resampled_.data(),
      &out_len);
    out = resampled_.data();
    out_frames = out_len;
    latency = speex_resampler_get_output_latency(resampler_);
  }

  // The resampler delays its output by latency samples; place it that much earlier
  const int64_t target = reference_->index_at(play_time) - latency;
  const int64_t tolerance = static_cast<int64_t>(out_rate) * REANCHOR_MS / 1000;
  bool reanchored = false;
  int64_t start = cursor_.place(target, out_frames, tolerance, reanchored);
  if (reanchored && resampler_ && samplerate != out_rate) {
    // A new run: its audio does not continue from what the resampler holds
    speex_resampler_reset_mem(resampler_);
  }
  reference_->add(start, out, out_frames);
}

}  // namespace audio2_stream
