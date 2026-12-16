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

#include "audio2_stream/EchoReference.hpp"

#include <speex/speex_resampler.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "audio2_stream/logging.hpp"

namespace audio2_stream
{

namespace
{
// Speex resampler quality, 0 (fastest) to 10 (best). The reference only needs to be close
// enough for the echo canceller's adaptive filter.
constexpr int RESAMPLER_QUALITY = 3;

// A ring slot: the stamp in the high 32 bits, the sample's float bits in the low 32
inline uint64_t pack(uint32_t stamp, float sample)
{
  uint32_t bits = 0;
  std::memcpy(&bits, &sample, sizeof(bits));
  return (static_cast<uint64_t>(stamp) << 32) | bits;
}

constexpr uint32_t stamp_of(uint64_t slot) {return static_cast<uint32_t>(slot >> 32);}

inline float sample_of(uint64_t slot)
{
  const auto bits = static_cast<uint32_t>(slot);
  float sample = 0.0f;
  std::memcpy(&sample, &bits, sizeof(sample));
  return sample;
}

constexpr uint32_t stamp_for(int64_t index) {return static_cast<uint32_t>(index);}
}  // namespace

EchoReference::EchoReference(int samplerate, double seconds)
: samplerate_(samplerate),
  epoch_(Clock::now()),
  size_(samplerate > 0 ?
    static_cast<std::size_t>(std::max(1.0, std::ceil(seconds * samplerate))) : 0)
{
  if (samplerate <= 0) {
    throw std::invalid_argument("EchoReference samplerate must be positive");
  }
  slots_ = std::make_unique<std::atomic<uint64_t>[]>(size_);
  const auto size = static_cast<int64_t>(size_);
  for (int64_t i = 0; i < size; ++i) {
    // Empty: stamped with the (negative, never added) index one ring earlier
    slots_[static_cast<std::size_t>(i)].store(pack(stamp_for(i - size), 0.0f),
      std::memory_order_relaxed);
  }
}

int64_t EchoReference::index_at(Clock::time_point t) const
{
  const std::chrono::duration<double> since = t - epoch_;
  return static_cast<int64_t>(std::floor(since.count() * samplerate_));
}

// A slot's word is all its state, and nothing else is published with it, so relaxed ordering
// is enough: compare-and-swap alone keeps concurrent updates of one slot from being lost.
void EchoReference::add(int64_t start, const float * mono, std::size_t frames)
{
  const auto size = static_cast<int64_t>(size_);
  // Only the last ring's worth of a longer chunk can be kept
  if (static_cast<int64_t>(frames) > size) {
    mono += frames - size;
    start += static_cast<int64_t>(frames) - size;
    frames = static_cast<std::size_t>(size);
  }
  for (std::size_t i = 0; i < frames; ++i) {
    const int64_t index = start + static_cast<int64_t>(i);
    if (index < 0) {
      continue;
    }
    const uint32_t stamp = stamp_for(index);
    auto & slot = slots_[static_cast<std::size_t>(index % size)];
    uint64_t current = slot.load(std::memory_order_relaxed);
    uint64_t next = 0;
    do {
      // Sum with another stream's audio for this sample; replace anything else
      const float base = stamp_of(current) == stamp ? sample_of(current) : 0.0f;
      next = pack(stamp, base + mono[i]);
    } while (!slot.compare_exchange_weak(current, next, std::memory_order_relaxed));
  }
}

void EchoReference::read(int64_t start, float * out, std::size_t frames)
{
  const auto size = static_cast<int64_t>(size_);
  for (std::size_t i = 0; i < frames; ++i) {
    const int64_t index = start + static_cast<int64_t>(i);
    out[i] = 0.0f;
    if (index < 0) {
      continue;
    }
    const uint32_t stamp = stamp_for(index);
    auto & slot = slots_[static_cast<std::size_t>(index % size)];
    uint64_t current = slot.load(std::memory_order_relaxed);
    // Take the sample and empty the slot, unless a stream changed it meanwhile: then look again
    while (stamp_of(current) == stamp) {
      if (slot.compare_exchange_weak(current, pack(stamp_for(index - size), 0.0f),
        std::memory_order_relaxed))
      {
        out[i] = sample_of(current);
        break;
      }
    }
  }
}

int64_t EchoReferenceCursor::jump_frames(int samplerate) const
{
  const double seconds = std::max(JUMP_MS / 1000.0, JUMP_PERIODS * device_period_s_);
  return static_cast<int64_t>(std::llround(seconds * samplerate));
}

int64_t EchoReferenceCursor::place(
  int64_t target, std::size_t frames, int samplerate,
  bool & reanchored)
{
  const int64_t jump = jump_frames(samplerate);
  reanchored = !next_ || std::llabs(target - *next_) >= jump;
  const double smoothing_frames = SMOOTHING_S * samplerate;
  if (reanchored) {
    jump_ = next_ ? target - *next_ : 0;
    next_ = target;
    offset_ = 0.0;
    // Once per anchor, so placing a chunk while settling does not allocate
    settle_offsets_.clear();
    const double chunk_frames = static_cast<double>(std::max<std::size_t>(frames, 1));
    settle_offsets_.reserve(static_cast<std::size_t>(smoothing_frames / chunk_frames) + 1);
    settle_frames_ = 0;
    settled_ = false;
    correction_ = 0;
  } else {
    const int64_t measured = target - *next_;
    // Average the offset over SMOOTHING_S of audio
    const double weight = std::min(1.0, static_cast<double>(frames) / smoothing_frames);
    offset_ += weight * (static_cast<double>(measured) - offset_);
    const double deadband = static_cast<double>(samplerate) * DEADBAND_MS / 1000.0;
    if (!settled_) {
      settle_offsets_.push_back(measured);
      settle_frames_ += frames;
      if (static_cast<double>(settle_frames_) >= smoothing_frames) {
        auto middle = settle_offsets_.begin() + static_cast<std::ptrdiff_t>(
          settle_offsets_.size() / 2);
        std::nth_element(settle_offsets_.begin(), middle, settle_offsets_.end());
        correction_ = *middle;
        settled_ = true;
        if (static_cast<double>(std::llabs(correction_)) > deadband) {
          // More than jitter: the first chunk's time was off, as a playback device's is before
          // it starts playing. Move there at once, so that the canceller re-adapts once, rather
          // than failing to adapt for as long as it would take to move a sample per chunk.
          *next_ += correction_;
          correction_ = 0;
          // The average, from zero at the anchor, still lags the offset: what is measured from
          // here on is centred on the new placement
          offset_ = 0.0;
        }
      }
    } else if (correction_ != 0) {
      const int64_t step = correction_ > 0 ? 1 : -1;
      *next_ += step;
      offset_ -= static_cast<double>(step);
      correction_ -= step;
    } else if (offset_ > deadband) {
      // Measured later than placed: skip a sample
      *next_ += 1;
      offset_ -= 1.0;
    } else if (offset_ < -deadband) {
      *next_ -= 1;
      offset_ += 1.0;
    }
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
  bool reanchored = false;
  int64_t start = cursor_.place(target, out_frames, out_rate, reanchored);
  if (reanchored && resampler_ && samplerate != out_rate) {
    // A new run: its audio does not continue from what the resampler holds
    speex_resampler_reset_mem(resampler_);
  }
  if (reanchored && cursor_.last_jump() != 0) {
    // At most one every few seconds, since a device in trouble can cause many
    static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(logging::stream(), throttle_clock, 5000,
      "Played audio's timing jumped by %.1f ms (an underrun?); echo cancellation will re-adapt",
      1000.0 * static_cast<double>(cursor_.last_jump()) / out_rate);
  }
  reference_->add(start, out, out_frames);
}

}  // namespace audio2_stream
