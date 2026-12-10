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

#ifndef STREAM_TEST_ACCESS_HPP_
#define STREAM_TEST_ACCESS_HPP_

#include <cstdint>
#include <vector>

#include "audio2_stream/AudioStream.hpp"

// What tests do to a stream that its own interface does not offer: set its state or format
// directly, run its source on the test's thread, and queue audio without waking the sink
struct AudioStreamTestAccess
{
  static void set_stopping(AudioStream & stream, bool stopping)
  {
    stream.shutdown_flag_.store(stopping);
  }

  static void set_format(AudioStream & stream, int samplerate, int channels)
  {
    stream.samplerate_ = samplerate;
    stream.channels_ = channels;
  }

  // Wake the sink as if audio had been queued
  static void wake(AudioStream & stream)
  {
    stream.data_available_.store(true);
    stream.data_available_.notify_one();
  }

  static bool data_available(const AudioStream & stream)
  {
    return stream.data_available_.load();
  }

  // Queue a chunk without waking the sink
  static bool push_quietly(AudioStream & stream, const std::vector<uint8_t> & chunk)
  {
    return stream.queue_.push(chunk);
  }

  static AudioTerminal & source(AudioStream & stream)
  {
    return *stream.source_;
  }

  static void process_raw(
    AudioStream & stream, std::vector<uint8_t> & audio_data,
    SfgRwFormat r_format)
  {
    stream.process_raw(audio_data, r_format);
  }
};

#endif  // STREAM_TEST_ACCESS_HPP_
