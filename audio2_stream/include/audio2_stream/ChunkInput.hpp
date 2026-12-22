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

#ifndef AUDIO2_STREAM__CHUNKINPUT_HPP_
#define AUDIO2_STREAM__CHUNKINPUT_HPP_

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>

#include "audio2_stream/AudioTransport.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// The chunks a node receives from an endpoint of an audio transport, delivered from the node's
// executor in its default callback group, as a subscription's messages are, so that the node
// needs no locking of its own. A transport that calls back from the executor itself (such as
// ros) calls the node directly; for others, chunks are queued and handed over by a timer.
// Receiving stops when the ChunkInput is destroyed.
class AUDIO2_STREAM_PUBLIC ChunkInput
{
public:
  // How often queued chunks are handed to the node, for a transport that calls back from its
  // own threads
  static constexpr std::chrono::milliseconds POLL_PERIOD{5};
  // Most chunks queued for the node; more are dropped, with a warning
  static constexpr std::size_t MAX_QUEUED = 1000;

  // Receive the chunks sent to endpoint through transport, passing each to on_chunk. Call from
  // the node's thread. Returns an error message, leaving input unset, if the transport cannot
  // listen.
  static std::optional<std::string> open(
    rclcpp::Node & node, std::shared_ptr<AudioTransport> transport, const std::string & endpoint,
    const ChunkCallback & on_chunk, std::unique_ptr<ChunkInput> & input);

  ~ChunkInput();
  ChunkInput(const ChunkInput &) = delete;
  ChunkInput & operator=(const ChunkInput &) = delete;

private:
  struct Inbox;
  ChunkInput() = default;

  // Destroyed in the reverse order: the listener first, so no more chunks arrive, and the
  // transport last
  std::shared_ptr<AudioTransport> transport_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<Inbox> inbox_;
  std::unique_ptr<ChunkListener> listener_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__CHUNKINPUT_HPP_
