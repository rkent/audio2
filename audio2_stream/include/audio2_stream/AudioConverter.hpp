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

#ifndef AUDIO2_STREAM__AUDIOCONVERTER_HPP_
#define AUDIO2_STREAM__AUDIOCONVERTER_HPP_

// Converts interleaved float audio of any sample rate and channel count to a fixed one, as a
// stream goes on: for a speech-to-text engine's input, or a bridge to a fixed-format topic.

#include <cstddef>
#include <vector>

#include "audio2_stream/visibility_control.hpp"

// SpeexDSP's resampler, declared as in <speex/speex_resampler.h>
struct SpeexResamplerState_;

namespace audio2_stream
{

class AUDIO2_STREAM_PUBLIC AudioConverter
{
public:
  // The format to convert to
  AudioConverter(int samplerate, int channels);
  ~AudioConverter();

  AudioConverter(const AudioConverter &) = delete;
  AudioConverter & operator=(const AudioConverter &) = delete;

  // Convert frames frames of interleaved audio at samplerate with channels channels, following
  // the audio converted before; the result is in out (replaced). Mono goes to every channel, more
  // channels to mono as their mean, and otherwise channels are kept or dropped in order. A
  // resampler holds back some audio; flush() pushes it out. Throws std::runtime_error if the
  // resampler cannot be created.
  void convert(
    const float * samples, std::size_t frames, int samplerate, int channels,
    std::vector<float> & out);

  // The audio the resampler still holds, pushed out with silence, into out (replaced)
  void flush(std::vector<float> & out);

  int samplerate() const {return samplerate_;}
  int channels() const {return channels_;}

private:
  void resample(const float * in, std::size_t frames, std::vector<float> & out);

  int samplerate_;
  int channels_;
  SpeexResamplerState_ * resampler_ = nullptr;
  int resampler_rate_ = 0;
  std::vector<float> mixed_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__AUDIOCONVERTER_HPP_
