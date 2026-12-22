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

#ifndef AUDIO2_STREAM__CHUNKSINK_HPP_
#define AUDIO2_STREAM__CHUNKSINK_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/clock.hpp"

namespace audio2_stream
{

// A sink that sends its stream's audio, chunk by chunk, through an audio transport's writer:
// one chunk of the stream's queue_frames() frames each period, numbered from 1, then the end of
// the stream, which it sends however the stream ends. Like MessageSink, it does not shut the
// stream down itself: its owner does, once sink_done().
class AUDIO2_STREAM_PUBLIC ChunkSink : public AudioTerminal
{
public:
  struct Options
  {
    std::string description;
    // How the stream is handled relative to other streams (StreamHeader::HANDLE_*)
    uint8_t handle = audio2_stream_msgs::msg::StreamHeader::HANDLE_MIX;
    // The frame of the audio's source, such as the microphone's
    std::string frame_id;
    // The clock that stamps chunks, normally the node's; nullptr for the system time
    rclcpp::Clock::SharedPtr clock;
  };

  // writer comes from transport, which is kept until the writer is destroyed
  ChunkSink(
    std::shared_ptr<AudioTransport> transport, std::unique_ptr<ChunkWriter> writer,
    Options options);
  ~ChunkSink() override;

  void run(AudioStream * audio_stream) override;

private:
  // A chunk of the stream, with its stamp, but no sequence or audio
  ChunkEvent make_chunk(const AudioStream & audio_stream) const;

  // Declared first, so it is destroyed after the writer
  std::shared_ptr<AudioTransport> transport_;
  std::unique_ptr<ChunkWriter> writer_;
  Options options_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__CHUNKSINK_HPP_
