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

#ifndef AUDIO2_STREAM__ECHOCANCELLER_HPP_
#define AUDIO2_STREAM__ECHOCANCELLER_HPP_

// Acoustic echo cancellation with SpeexDSP: removes the speaker signal (the reference, see
// EchoReference.hpp) from microphone audio, then suppresses the echo the adaptive filter leaves
// and, optionally, noise.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "audio2_stream/visibility_control.hpp"

// SpeexDSP states, declared as in <speex/speex_echo.h> and <speex/speex_preprocess.h>
struct SpeexEchoState_;
struct SpeexPreprocessState_;

namespace audio2_stream
{

class AUDIO2_STREAM_PUBLIC EchoCanceller
{
public:
  struct Options
  {
    int samplerate = 48000;
    // Microphone channels; each is cancelled separately against the same mono reference
    int channels = 1;
    // Length of the echo the filter models, in milliseconds: the room's reverberation plus any
    // error in aligning the reference with the microphone
    int tail_ms = 200;
    // Also suppress stationary noise
    bool noise_suppress = false;
    // Processing frame length, in milliseconds
    int frame_ms = 10;
  };

  explicit EchoCanceller(const Options & options);
  ~EchoCanceller();
  EchoCanceller(const EchoCanceller &) = delete;
  EchoCanceller & operator=(const EchoCanceller &) = delete;

  // Cancel the echo in frames frames of microphone audio (interleaved float, options.channels
  // channels), replacing it in place, given the reference for the same frames (mono float).
  // Audio is processed in whole frames, so the output is delayed by frame_size() frames; the
  // first call's output starts with that much silence.
  void process(float * mic, const float * reference, std::size_t frames);

  // Frames per processing frame
  std::size_t frame_size() const {return frame_size_;}
  const Options & options() const {return options_;}

private:
  void process_frame();
  // Destroy the SpeexDSP states
  void release();

  Options options_;
  std::size_t frame_size_;
  std::vector<SpeexEchoState_ *> echo_;
  std::vector<SpeexPreprocessState_ *> preprocess_;
  // Input not yet processed: microphone (interleaved) and reference
  std::vector<float> mic_in_;
  std::vector<float> ref_in_;
  // Processed microphone audio (interleaved) not yet returned
  std::vector<float> out_;
  // One processing frame, per channel, as SpeexDSP takes it
  std::vector<int16_t> rec_;
  std::vector<int16_t> play_;
  std::vector<int16_t> clean_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__ECHOCANCELLER_HPP_
