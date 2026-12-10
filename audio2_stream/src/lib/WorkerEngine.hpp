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

#ifndef LIB__WORKERENGINE_HPP_
#define LIB__WORKERENGINE_HPP_

// Internal to the audio2_stream library; not installed.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "audio2_stream/TtsEngine.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "boost/lockfree/spsc_queue.hpp"
#include "subprocess.hpp"

namespace audio2_stream
{

// A text-to-speech engine that runs a worker program and talks to it over its stdin and
// stdout (doc/tts_worker_protocol.md). The worker is started by initialize() and kept running;
// if it exits, it is started again for the next request.
//
// A reader thread parses the worker's frames into a lock-free queue. synthesize() waits on an
// atomic sequence number that the reader thread, wake() and the worker's exit all change.
class AUDIO2_STREAM_PUBLIC WorkerEngine : public TtsEngine
{
public:
  static constexpr int PROTOCOL_VERSION = 1;
  static constexpr std::chrono::seconds DEFAULT_START_TIMEOUT{60};
  // How long a worker has to finish a cancelled request, or to exit when asked
  static constexpr std::chrono::seconds STOP_TIMEOUT{2};
  // Largest frame payload accepted from a worker
  static constexpr uint32_t MAX_PAYLOAD = 16 * 1024 * 1024;

  // argv runs the worker. start_timeout, if set, overrides the node parameter
  // tts_worker_start_timeout.
  explicit WorkerEngine(
    std::vector<std::string> argv,
    std::optional<std::chrono::milliseconds> start_timeout = std::nullopt);
  ~WorkerEngine() override;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::optional<std::string> synthesize(
    const TtsParams & params,
    const FormatCallback & on_format,
    const AudioCallback & on_audio,
    const std::atomic<bool> & stop) override;
  std::vector<std::string> voices() const override {return voices_;}
  void wake() override;

private:
  struct Frame
  {
    char type = 0;
    std::vector<uint8_t> payload;
  };

  // Start the worker and wait for its hello frame
  std::optional<std::string> start_worker();
  // Ask the worker to exit, and make it if it does not (at once if it is not responding);
  // join the reader thread
  void stop_worker(bool responding = true);
  void read_frames();
  // Wait until the queue has a frame or wake_seq_ changes, or the deadline passes
  std::optional<Frame> next_frame(
    const std::optional<std::chrono::steady_clock::time_point> & deadline);
  bool send(const std::string & json_line);
  void bump();

  std::vector<std::string> argv_;
  std::optional<std::chrono::milliseconds> start_timeout_;
  std::string name_ = "worker";
  rclcpp::Logger logger_;
  std::vector<std::string> voices_;

  std::unique_ptr<Subprocess> process_;
  std::unique_ptr<std::thread> reader_;
  boost::lockfree::spsc_queue<Frame> frames_{256};
  // Changed (and waited on) whenever there is something new to look at: a frame, the
  // worker's exit, room in the queue, or a wake()
  std::atomic<uint32_t> wake_seq_{0};
  // The reader thread has seen the worker's stdout close, or a protocol error
  std::atomic<bool> worker_done_{false};
  // Set to make the reader thread stop waiting for room in the queue
  std::atomic<bool> stopping_{false};
  uint32_t next_id_ = 0;
};

}  // namespace audio2_stream

#endif  // LIB__WORKERENGINE_HPP_
