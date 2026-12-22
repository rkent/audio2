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

#ifndef AUDIO2_STREAM__CHUNKEVENT_HPP_
#define AUDIO2_STREAM__CHUNKEVENT_HPP_

// A chunk of a stream of audio as its consumers see it (playback, speech-to-text, recording),
// whatever carried it. AudioChunk messages are one transport: decode_chunk() in chunk_codec.hpp
// turns one into a ChunkEvent.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/time.hpp"

namespace audio2_stream
{

// Interleaved float samples, full scale +-1, in samplerate and channels
struct DecodedAudio
{
  int samplerate = 0;
  int channels = 0;
  std::vector<float> samples;

  std::size_t frames() const
  {
    return channels > 0 ? samples.size() / static_cast<std::size_t>(channels) : 0;
  }
};

// The UUID that tells a stream from the others of a transport (RFC 9562, as in
// unique_identifier_msgs/UUID)
using StreamId = std::array<uint8_t, 16>;

struct ChunkEvent
{
  StreamId stream_id{};
  // The chunk's place in its stream, counting from 1, so that consumers can tell chunks that
  // were lost, repeated or reordered (see ChunkSequence). Unused when end is set.
  uint32_t sequence = 0;
  // The stream has ended. An end event has no audio.
  bool end = false;
  // How the stream is handled relative to other streams: a StreamHeader::HANDLE_* value
  uint8_t handle = 0;
  std::string description;
  // When the audio was captured, and the frame of its source, such as the microphone's
  rclcpp::Time stamp;
  std::string frame_id;
  // The chunk's audio. A transport gives an audio event a format (samplerate and channels
  // above 0).
  DecodedAudio audio;
};

// Follows the order of the chunks of one stream, for a consumer that keeps the stream's timing
// (speech-to-text, recording): it finds chunks repeated or arriving late, which are not to be
// used, and how much silence fills the place of chunks lost before one. Not thread safe.
class AUDIO2_STREAM_PUBLIC ChunkSequence
{
public:
  struct Next
  {
    // The chunk is repeated, or arrives after a later one: it is not to be used
    bool stale = false;
    // Chunks lost just before this one, and the silence that fills their place: gap_frames
    // frames at the previous chunk's samplerate and channels, at most max_gap_seconds of it
    uint32_t lost = 0;
    std::size_t gap_frames = 0;
    int gap_samplerate = 0;
    int gap_channels = 0;
  };

  // Place chunk, an audio event of the stream (not its end), after the chunks before it, and
  // record it unless it is stale. The first chunk is never stale, and follows no gap.
  Next next(const ChunkEvent & chunk, double max_gap_seconds);
  // Whether a chunk has been placed
  bool started() const {return started_;}

private:
  bool started_ = false;
  uint32_t last_sequence_ = 0;
  // Frames of the last chunk, for the length of a gap, and its format
  std::size_t chunk_frames_ = 0;
  int samplerate_ = 0;
  int channels_ = 0;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__CHUNKEVENT_HPP_
