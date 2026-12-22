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

#include "audio2_stream/ChunkInput.hpp"

#include <deque>
#include <mutex>
#include <utility>

namespace audio2_stream
{

// Chunks from the transport's threads, waiting for the node's executor
struct ChunkInput::Inbox
{
  std::mutex mutex;
  std::deque<ChunkEvent> chunks;
  rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.transport");
  std::string endpoint;
};

std::optional<std::string> ChunkInput::open(
  rclcpp::Node & node, std::shared_ptr<AudioTransport> transport, const std::string & endpoint,
  const ChunkCallback & on_chunk, std::unique_ptr<ChunkInput> & input)
{
  if (!transport) {
    return std::string("no audio transport");
  }
  if (!on_chunk) {
    return std::string("no callback");
  }
  std::unique_ptr<ChunkInput> made(new ChunkInput());
  made->transport_ = transport;
  ChunkCallback deliver = on_chunk;
  if (!transport->calls_from_executor()) {
    auto inbox = std::make_shared<Inbox>();
    inbox->logger = node.get_logger();
    inbox->endpoint = endpoint;
    made->inbox_ = inbox;
    // The inbox outlives the input in this callback, in case the transport calls it late
    deliver = [inbox](ChunkEvent chunk) {
        std::lock_guard<std::mutex> lock(inbox->mutex);
        if (inbox->chunks.size() >= MAX_QUEUED) {
          static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(inbox->logger, throttle_clock, 1000,
            "The node is not keeping up with the audio chunks of %s: dropping chunks beyond %zu "
            "waiting", inbox->endpoint.c_str(), MAX_QUEUED);
          return;
        }
        inbox->chunks.push_back(std::move(chunk));
      };
    made->timer_ = node.create_wall_timer(POLL_PERIOD, [inbox, on_chunk]() {
          std::deque<ChunkEvent> taken;
          {
            std::lock_guard<std::mutex> lock(inbox->mutex);
            taken.swap(inbox->chunks);
          }
          for (auto & chunk : taken) {
            on_chunk(std::move(chunk));
          }
        });
  }
  if (auto err = transport->listen(endpoint, std::move(deliver), made->listener_)) {
    return err;
  }
  input = std::move(made);
  return std::nullopt;
}

ChunkInput::~ChunkInput()
{
  listener_.reset();  // No more chunks
  if (timer_) {
    timer_->cancel();
  }
}

}  // namespace audio2_stream
