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

#ifndef AUDIO2_STREAM__AUDIOTRANSPORT_HPP_
#define AUDIO2_STREAM__AUDIOTRANSPORT_HPP_

// The interface of audio transport plugins, which carry streams of audio chunks (ChunkEvent)
// between nodes, or between a node and something else: see doc/audio_transport.md.

#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "audio2_stream/ChunkEvent.hpp"
#include "rclcpp/node.hpp"

namespace audio2_stream
{

// Sends the chunks of streams to an endpoint
class ChunkWriter
{
public:
  virtual ~ChunkWriter() = default;

  // Send a chunk: an audio chunk, or the end of its stream (chunk.end). Calls come from one
  // thread at a time, a stream's chunks in order: audio numbered from 1, then the end, which
  // ChunkSink sends even after an error. A writer may carry several streams, told apart by
  // stream_id. It should not wait for the receiver: it is called at the pace of the audio.
  // Returns an error message if the chunk cannot be sent; the stream then ends.
  virtual std::optional<std::string> write(const ChunkEvent & chunk) = 0;
};

// Receives chunks from an endpoint until it is destroyed. Once its destructor has returned,
// its callback is not called again. It must not be destroyed from its own callback.
class ChunkListener
{
public:
  virtual ~ChunkListener() = default;
};

// Called with each chunk a listener receives, from the streams of any writer to its endpoint.
// Calls for one listener never overlap, and come in the order the transport received the
// chunks, but they may come from any thread: the node's executor, or one of the transport's.
// Chunks may be lost, repeated or reordered, as the transport allows (see ChunkSequence).
using ChunkCallback = std::function<void (ChunkEvent chunk)>;

// A way to carry streams of audio chunks: a pluginlib plugin of audio2_stream::AudioTransport,
// exported for package audio2_stream, whose class name is the transport's name. Writers and
// listeners must not outlive the transport that made them; keep its shared_ptr (from
// AudioTransportRegistry) as long as they are in use. Not called from several threads at once,
// except as ChunkWriter and ChunkCallback say.
class AudioTransport
{
public:
  virtual ~AudioTransport() = default;

  // Prepare the transport. Called once, on first use, from the node's thread. name is the
  // transport's name; parameters a transport declares on node should start with it
  // ("name.parameter"). Keep the constructor cheap: every installed transport is constructed
  // when a node loads them. Returns an error message on failure; initialization is then
  // retried on next use.
  virtual std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) = 0;

  // A writer to endpoint, whose meaning is the transport's: a topic, a URL, a name. Returns an
  // error message, leaving writer unset, if it cannot be opened.
  virtual std::optional<std::string> open_writer(
    const std::string & endpoint,
    std::unique_ptr<ChunkWriter> & writer) = 0;

  // Start receiving chunks sent to endpoint, passing each to on_chunk until listener is
  // destroyed. Returns an error message, leaving listener unset, if it cannot listen.
  virtual std::optional<std::string> listen(
    const std::string & endpoint, ChunkCallback on_chunk,
    std::unique_ptr<ChunkListener> & listener) = 0;

  // True if every listener's callback is called from the executor of the node given to
  // initialize(), in its default callback group, as a subscription's is. Then ChunkInput calls
  // a node back directly; otherwise it hands each chunk to the node's executor first.
  virtual bool calls_from_executor() const {return false;}
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__AUDIOTRANSPORT_HPP_
