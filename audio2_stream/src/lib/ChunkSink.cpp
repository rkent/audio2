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

#include "audio2_stream/ChunkSink.hpp"

#include <cassert>
#include <chrono>
#include <cstddef>
#include <thread>
#include <utility>
#include <vector>

#include "audio2_stream/logging.hpp"

namespace audio2_stream
{

ChunkSink::ChunkSink(
  std::shared_ptr<AudioTransport> transport, std::unique_ptr<ChunkWriter> writer,
  Options options)
: AudioTerminal(),
  transport_(std::move(transport)),
  writer_(std::move(writer)),
  options_(std::move(options))
{
  // Chunks carry whatever samplerate and channel count the stream uses, so the default config
  // ranges apply
  are_parms_bound_ = true;
}

ChunkSink::~ChunkSink()
{
  writer_.reset();  // Before the transport that made it may go
}

ChunkEvent ChunkSink::make_chunk(const AudioStream & audio_stream) const
{
  ChunkEvent chunk;
  chunk.stream_id = audio_stream.uuid().uuid;
  chunk.handle = options_.handle;
  chunk.description = options_.description;
  chunk.frame_id = options_.frame_id;
  chunk.stamp = options_.clock ? options_.clock->now() : rclcpp::Clock().now();
  return chunk;
}

void ChunkSink::run(AudioStream * audio_stream)
{
  assert(audio_stream);
  RCLCPP_DEBUG(logging::stream(), "Sending <%s> through a transport",
    options_.description.c_str());
  // The queue holds float audio (SFG_RW_FORMAT)
  static_assert(SFG_RW_FORMAT == SFG_FLOAT);
  uint32_t sequence = 0;
  std::vector<uint8_t> audio_data;

  // The source fixes the stream's format before it queues its first chunk
  audio_stream->wait_for_data();
  const int channels = audio_stream->channels();
  const int samplerate = audio_stream->samplerate();
  if (samplerate <= 0 || channels <= 0) {
    // Stopped, or ended, before any audio: there is only the end to send
    RCLCPP_DEBUG(logging::stream(), "<%s> ended before its format was fixed",
      options_.description.c_str());
    ChunkEvent end = make_chunk(*audio_stream);
    end.end = true;
    if (auto err = writer_->write(end)) {
      audio_stream->report_error("Cannot send the end of <" + options_.description + ">: " +
        *err);
    }
    return;
  }

  // A chunk is sent each period, at the rate the audio plays. After the first chunk, the sink
  // relies on time only.
  const auto period = std::chrono::microseconds(static_cast<int64_t>(1'000'000.0 *
      audio_stream->queue_frames() / samplerate));
  auto next_time = std::chrono::steady_clock::now();

  while (true) {
    if (audio_stream->pop_chunk(audio_data)) {
      if (audio_data.empty()) {
        break;  // The source's end of stream
      }
      ChunkEvent chunk = make_chunk(*audio_stream);
      chunk.sequence = ++sequence;
      chunk.audio.samplerate = samplerate;
      chunk.audio.channels = channels;
      const auto * samples = reinterpret_cast<const float *>(audio_data.data());
      const std::size_t count = audio_data.size() / sizeof(float);
      chunk.audio.samples.assign(samples, samples + count);
      if (auto err = writer_->write(chunk)) {
        audio_stream->report_error("Cannot send chunk " + std::to_string(sequence) + " of <" +
          options_.description + ">: " + *err);
        break;
      }
    } else if (audio_stream->stopping() || audio_stream->end_of_stream()) {
      break;
    }
    next_time += period;
    std::this_thread::sleep_until(next_time);
  }

  // The end of the stream, however it ended, so that receivers do not wait for more
  ChunkEvent end = make_chunk(*audio_stream);
  end.end = true;
  if (auto err = writer_->write(end)) {
    audio_stream->report_error("Cannot send the end of <" + options_.description + ">: " + *err);
  }
  RCLCPP_DEBUG(logging::stream(), "Finished sending <%s>", options_.description.c_str());
}

}  // namespace audio2_stream
