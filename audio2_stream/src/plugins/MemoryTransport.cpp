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

// The built-in audio transport "memory": streams between writers and listeners of the same
// endpoint name in one process, such as nodes in one component container, or a test. A chunk is
// delivered to each listener from the writer's thread, before write() returns, so nothing is
// lost, repeated or reordered.

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "audio2_stream/AudioTransport.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace audio2_stream
{

namespace
{

// The listeners of every endpoint in the process
class Hub
{
public:
  struct Listening
  {
    // Held while the callback runs, so calls do not overlap and a listener can wait for its
    // last one to end
    std::mutex mutex;
    bool active = true;
    ChunkCallback on_chunk;
  };

  static Hub & instance()
  {
    static Hub hub;
    return hub;
  }

  std::shared_ptr<Listening> add(const std::string & endpoint, ChunkCallback on_chunk)
  {
    auto listening = std::make_shared<Listening>();
    listening->on_chunk = std::move(on_chunk);
    std::lock_guard<std::mutex> lock(mutex_);
    listeners_.emplace(endpoint, listening);
    return listening;
  }

  void remove(const std::string & endpoint, const std::shared_ptr<Listening> & listening)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto [first, last] = listeners_.equal_range(endpoint);
      for (auto it = first; it != last; ++it) {
        if (it->second == listening) {
          listeners_.erase(it);
          break;
        }
      }
    }
    // Wait for a call in progress, from a writer that found it before it was removed
    std::lock_guard<std::mutex> lock(listening->mutex);
    listening->active = false;
  }

  void deliver(const std::string & endpoint, const ChunkEvent & chunk)
  {
    std::vector<std::shared_ptr<Listening>> targets;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto [first, last] = listeners_.equal_range(endpoint);
      for (auto it = first; it != last; ++it) {
        targets.push_back(it->second);
      }
    }
    // Calls are made without the hub's lock, so a callback may write or listen
    for (const auto & listening : targets) {
      std::lock_guard<std::mutex> lock(listening->mutex);
      if (listening->active) {
        listening->on_chunk(chunk);
      }
    }
  }

private:
  std::mutex mutex_;
  std::multimap<std::string, std::shared_ptr<Hub::Listening>> listeners_;
};

class MemoryWriter : public ChunkWriter
{
public:
  explicit MemoryWriter(std::string endpoint)
  : endpoint_(std::move(endpoint)) {}

  std::optional<std::string> write(const ChunkEvent & chunk) override
  {
    Hub::instance().deliver(endpoint_, chunk);
    return std::nullopt;
  }

private:
  std::string endpoint_;
};

class MemoryListener : public ChunkListener
{
public:
  MemoryListener(std::string endpoint, ChunkCallback on_chunk)
  : endpoint_(std::move(endpoint)),
    listening_(Hub::instance().add(endpoint_, std::move(on_chunk))) {}

  ~MemoryListener() override
  {
    Hub::instance().remove(endpoint_, listening_);
  }

  MemoryListener(const MemoryListener &) = delete;
  MemoryListener & operator=(const MemoryListener &) = delete;

private:
  std::string endpoint_;
  std::shared_ptr<Hub::Listening> listening_;
};

}  // namespace

class MemoryTransport : public AudioTransport
{
public:
  std::optional<std::string> initialize(rclcpp::Node &, const std::string &) override
  {
    return std::nullopt;
  }

  std::optional<std::string> open_writer(
    const std::string & endpoint,
    std::unique_ptr<ChunkWriter> & writer) override
  {
    if (endpoint.empty()) {
      return std::string("the endpoint name is empty");
    }
    writer = std::make_unique<MemoryWriter>(endpoint);
    return std::nullopt;
  }

  std::optional<std::string> listen(
    const std::string & endpoint, ChunkCallback on_chunk,
    std::unique_ptr<ChunkListener> & listener) override
  {
    if (endpoint.empty()) {
      return std::string("the endpoint name is empty");
    }
    if (!on_chunk) {
      return std::string("no callback");
    }
    listener = std::make_unique<MemoryListener>(endpoint, std::move(on_chunk));
    return std::nullopt;
  }
};

}  // namespace audio2_stream

PLUGINLIB_EXPORT_CLASS(audio2_stream::MemoryTransport, audio2_stream::AudioTransport)
