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

#include "audio2_stream/AudioConverter.hpp"

#include <speex/speex_resampler.h>

#include <stdexcept>
#include <string>

namespace audio2_stream
{

namespace
{
// Speex resampler quality, 0 (fastest) to 10 (best)
constexpr int RESAMPLER_QUALITY = 5;
}  // namespace

AudioConverter::AudioConverter(int samplerate, int channels)
: samplerate_(samplerate), channels_(channels)
{
}

AudioConverter::~AudioConverter()
{
  if (resampler_) {
    speex_resampler_destroy(resampler_);
  }
}

void AudioConverter::convert(
  const float * samples, std::size_t frames, int samplerate, int channels,
  std::vector<float> & out)
{
  const int out_channels = channels_;
  mixed_.resize(frames * out_channels);
  for (std::size_t f = 0; f < frames; ++f) {
    const float * in = samples + f * channels;
    float * o = mixed_.data() + f * out_channels;
    if (out_channels == 1 && channels > 1) {
      float sum = 0.0f;
      for (int c = 0; c < channels; ++c) {
        sum += in[c];
      }
      o[0] = sum / static_cast<float>(channels);
    } else {
      // The same channels, the first of more, or mono copied to each
      for (int c = 0; c < out_channels; ++c) {
        o[c] = in[c % channels];
      }
    }
  }

  if (samplerate == samplerate_) {
    out.swap(mixed_);
    return;
  }
  if (samplerate != resampler_rate_) {
    if (resampler_) {
      speex_resampler_destroy(resampler_);
      resampler_ = nullptr;
    }
    int err = 0;
    resampler_ = speex_resampler_init(static_cast<spx_uint32_t>(out_channels),
        static_cast<spx_uint32_t>(samplerate), static_cast<spx_uint32_t>(samplerate_),
        RESAMPLER_QUALITY, &err);
    if (!resampler_) {
      throw std::runtime_error(std::string("cannot create resampler: ") +
              speex_resampler_strerror(err));
    }
    resampler_rate_ = samplerate;
  }
  resample(mixed_.data(), frames, out);
}

void AudioConverter::flush(std::vector<float> & out)
{
  out.clear();
  if (!resampler_) {
    return;
  }
  const auto latency = static_cast<std::size_t>(speex_resampler_get_input_latency(resampler_));
  std::vector<float> silence(latency * channels_, 0.0f);
  resample(silence.data(), latency, out);
}

void AudioConverter::resample(const float * in, std::size_t frames, std::vector<float> & out)
{
  const auto out_capacity = frames * samplerate_ / resampler_rate_ + 64;
  out.resize(out_capacity * channels_);
  std::size_t in_done = 0;
  std::size_t out_done = 0;
  while (in_done < frames && out_done < out_capacity) {
    auto in_len = static_cast<spx_uint32_t>(frames - in_done);
    auto out_len = static_cast<spx_uint32_t>(out_capacity - out_done);
    speex_resampler_process_interleaved_float(resampler_,
      in + in_done * channels_, &in_len,
      out.data() + out_done * channels_, &out_len);
    if (in_len == 0 && out_len == 0) {
      break;
    }
    in_done += in_len;
    out_done += out_len;
  }
  out.resize(out_done * channels_);
}

}  // namespace audio2_stream
