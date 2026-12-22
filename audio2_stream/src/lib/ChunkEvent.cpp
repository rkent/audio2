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

#include "audio2_stream/ChunkEvent.hpp"

#include <algorithm>

namespace audio2_stream
{

ChunkSequence::Next ChunkSequence::next(const ChunkEvent & chunk, double max_gap_seconds)
{
  Next result;
  if (started_ && chunk.sequence <= last_sequence_) {
    result.stale = true;
    return result;
  }
  if (started_ && chunk.sequence > last_sequence_ + 1 && chunk_frames_ > 0) {
    result.lost = chunk.sequence - last_sequence_ - 1;
    const auto max_gap = static_cast<std::size_t>(std::max(0.0, max_gap_seconds) * samplerate_);
    result.gap_frames = std::min(static_cast<std::size_t>(result.lost) * chunk_frames_, max_gap);
    result.gap_samplerate = samplerate_;
    result.gap_channels = channels_;
  }
  started_ = true;
  last_sequence_ = chunk.sequence;
  chunk_frames_ = chunk.audio.frames();
  samplerate_ = chunk.audio.samplerate;
  channels_ = chunk.audio.channels;
  return result;
}

}  // namespace audio2_stream
