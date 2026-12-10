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

// What tests do to a stream that its own interface does not offer
struct AudioStreamTestAccess
{
  // Queue a chunk without waking the sink, so that it is still queued when the test next acts
  // on the stream (stops it, say)
  static bool push_quietly(AudioStream & stream, const std::vector<uint8_t> & chunk)
  {
    return stream.enqueue(chunk.data(), chunk.size());
  }

  // The stream's source, to run on the test's thread without starting the stream
  static AudioTerminal & source(AudioStream & stream)
  {
    return *stream.source_;
  }
};

#endif  // STREAM_TEST_ACCESS_HPP_
