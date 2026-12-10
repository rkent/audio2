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

#ifndef AUDIO2_STREAM__STTSTREAM_HPP_
#define AUDIO2_STREAM__STTSTREAM_HPP_

// Transcription of one stream of AudioChunk messages with a speech-to-text engine
// (audio2_stt_node).

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "audio2_stream/SttEngine.hpp"
#include "audio2_stream/SttEngineRegistry.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "audio2_stream_msgs/msg/audio_chunk.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// Feeds the audio of one stream (one UUID) to a session of an engine. Chunks are decoded and
// queued from the caller's thread; a thread of the stream's own initializes the engine if need
// be, waits for its turn on an engine that is not thread-safe, converts the audio to the
// engine's input format (channels and sample rate), and runs the session, so a slow engine never
// holds up the caller.
//
// Chunks lost in transit (missing sequence numbers) are fed as silence, so the times of results
// stay right.
class AUDIO2_STREAM_PUBLIC SttStream
{
public:
  using Clock = std::chrono::steady_clock;
  // A result, with the times its speech starts and ends: the chunk_start_time of the stream's
  // first chunk, plus the result's offsets
  using ResultCallback = std::function<void (
        const SttTranscript & transcript, const rclcpp::Time & start, const rclcpp::Time & end)>;

  struct Options
  {
    // Most audio held waiting for the engine, in seconds. Audio beyond it is dropped, with a
    // warning.
    double max_queued_seconds = 60.0;
    // Longest gap of lost chunks filled with silence, in seconds
    double max_gap_seconds = 10.0;
  };

  // on_result is called with each result, from the stream's thread
  SttStream(
    std::shared_ptr<SttEngineSlot> slot, SttParams params, ResultCallback on_result,
    Options options);
  // Abandons the session if it has not finished: no more results are delivered
  ~SttStream();
  SttStream(const SttStream &) = delete;
  SttStream & operator=(const SttStream &) = delete;

  // A chunk of the stream, received at now. An end-of-stream chunk finishes the stream. Returns
  // a message for a chunk that is not used in full (cannot be decoded, out of order, lost
  // chunks before it, the queue is full).
  std::optional<std::string> feed(
    const audio2_stream_msgs::msg::AudioChunk & chunk,
    Clock::time_point now);
  // No more audio is coming: the session transcribes what it has, then ends
  void finish();
  // Wait until the session has ended, at most timeout. Returns true if it has.
  bool wait_done(std::chrono::milliseconds timeout);
  // The session has ended (finished, failed or stopped)
  bool done() const;
  // Why the session failed, once it has ended; nullopt if it finished or was stopped
  std::optional<std::string> error() const;
  // Stop the session without waiting for it to finish
  void stop();

  // When the last chunk arrived
  Clock::time_point last_chunk() const;
  const std::string & provider() const;
  const std::string & description() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__STTSTREAM_HPP_
