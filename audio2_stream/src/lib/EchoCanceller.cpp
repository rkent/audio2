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

#include "audio2_stream/EchoCanceller.hpp"

#include <speex/speex_echo.h>
#include <speex/speex_preprocess.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace audio2_stream
{

namespace
{
// SpeexDSP processes 16-bit samples
int16_t to_int16(float v)
{
  const float scaled = std::round(v * 32767.0f);
  return static_cast<int16_t>(std::clamp(scaled, -32768.0f, 32767.0f));
}

float to_float(int16_t v)
{
  return static_cast<float>(v) / 32768.0f;
}
}  // namespace

EchoCanceller::EchoCanceller(const Options & options)
: options_(options)
{
  if (options.samplerate <= 0 || options.channels <= 0 || options.tail_ms <= 0 ||
    options.frame_ms <= 0)
  {
    throw std::invalid_argument("EchoCanceller options must be positive");
  }
  frame_size_ = static_cast<std::size_t>(std::max(1, options.samplerate * options.frame_ms / 1000));
  const int tail = std::max(static_cast<int>(frame_size_),
      options.samplerate * options.tail_ms / 1000);
  int samplerate = options.samplerate;
  for (int c = 0; c < options.channels; ++c) {
    SpeexEchoState * echo = speex_echo_state_init(static_cast<int>(frame_size_), tail);
    SpeexPreprocessState * pre = speex_preprocess_state_init(static_cast<int>(frame_size_),
        samplerate);
    if (!echo || !pre) {
      if (echo) {
        speex_echo_state_destroy(echo);
      }
      if (pre) {
        speex_preprocess_state_destroy(pre);
      }
      release();
      throw std::runtime_error("Cannot create SpeexDSP echo canceller");
    }
    speex_echo_ctl(echo, SPEEX_ECHO_SET_SAMPLING_RATE, &samplerate);
    speex_preprocess_ctl(pre, SPEEX_PREPROCESS_SET_ECHO_STATE, echo);
    int denoise = options.noise_suppress ? 1 : 0;
    speex_preprocess_ctl(pre, SPEEX_PREPROCESS_SET_DENOISE, &denoise);
    echo_.push_back(echo);
    preprocess_.push_back(pre);
  }
  rec_.resize(frame_size_);
  play_.resize(frame_size_);
  clean_.resize(frame_size_);
  // Output lags input by one frame, so every call returns as many frames as it is given
  out_.assign(frame_size_ * options.channels, 0.0f);
}

EchoCanceller::~EchoCanceller()
{
  release();
}

void EchoCanceller::release()
{
  for (auto * pre : preprocess_) {
    speex_preprocess_state_destroy(pre);
  }
  preprocess_.clear();
  for (auto * echo : echo_) {
    speex_echo_state_destroy(echo);
  }
  echo_.clear();
}

void EchoCanceller::process(float * mic, const float * reference, std::size_t frames)
{
  const std::size_t channels = static_cast<std::size_t>(options_.channels);
  mic_in_.insert(mic_in_.end(), mic, mic + frames * channels);
  ref_in_.insert(ref_in_.end(), reference, reference + frames);
  while (ref_in_.size() >= frame_size_) {
    process_frame();
  }
  // out_ holds at least frames frames: one frame of lag plus everything processed
  std::copy(out_.begin(), out_.begin() + frames * channels, mic);
  out_.erase(out_.begin(), out_.begin() + frames * channels);
}

void EchoCanceller::process_frame()
{
  const std::size_t channels = static_cast<std::size_t>(options_.channels);
  for (std::size_t i = 0; i < frame_size_; ++i) {
    play_[i] = to_int16(ref_in_[i]);
  }
  const std::size_t out_start = out_.size();
  out_.resize(out_start + frame_size_ * channels);
  for (std::size_t c = 0; c < channels; ++c) {
    for (std::size_t i = 0; i < frame_size_; ++i) {
      rec_[i] = to_int16(mic_in_[i * channels + c]);
    }
    speex_echo_cancellation(echo_[c], rec_.data(), play_.data(), clean_.data());
    speex_preprocess_run(preprocess_[c], clean_.data());
    for (std::size_t i = 0; i < frame_size_; ++i) {
      out_[out_start + i * channels + c] = to_float(clean_[i]);
    }
  }
  mic_in_.erase(mic_in_.begin(), mic_in_.begin() + frame_size_ * channels);
  ref_in_.erase(ref_in_.begin(), ref_in_.begin() + frame_size_);
}

}  // namespace audio2_stream
