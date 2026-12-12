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

#ifndef AUDIO2_STREAM__TTSENGINEREGISTRY_HPP_
#define AUDIO2_STREAM__TTSENGINEREGISTRY_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "audio2_stream/EngineSlot.hpp"
#include "audio2_stream/TtsEngine.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// Log text and logger for text-to-speech engines
template<>
struct EngineTraits<TtsEngine>
{
  static constexpr const char * KIND = "text-to-speech";
  static const rclcpp::Logger & logger()
  {
    static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.tts.registry");
    return logger;
  }
};

// One engine of the registry (see EngineSlot)
using TtsEngineSlot = EngineSlot<TtsEngine>;

// The text-to-speech engines available to TtsSource, by provider name. The set of engines is
// fixed when the registry is constructed, so lookups need no locking.
class AUDIO2_STREAM_PUBLIC TtsEngineRegistry
{
public:
  static constexpr std::chrono::seconds DEFAULT_RETRY_INTERVAL{10};
  // ament index resource type under which packages register text-to-speech workers
  // (doc/tts_worker_protocol.md)
  static constexpr const char * WORKER_RESOURCE_TYPE = "audio2_stream_tts_workers";
  // Provider used when a request names none, unless DEFAULT_PROVIDER_PARAMETER says otherwise.
  // The built-in flite engine plugin, built only when Flite's library is found; where it is
  // not, the first installed worker is used instead.
  static constexpr const char * DEFAULT_PROVIDER = "flite";
  // Node parameter (a string) naming the provider used when a request names none. If the node
  // does not declare it, DEFAULT_PROVIDER is used. If it is empty or names a provider that is
  // not installed, a warning is logged and the first installed worker in name order is used.
  static constexpr const char * DEFAULT_PROVIDER_PARAMETER = "tts_default_provider";

  // Construct every engine, in order of precedence: pluginlib plugins of
  // audio2_stream::TtsEngine, registered workers, and the HTTP templates installed in
  // templates/tts. A name taken by an earlier source is not replaced by a later one.
  // Engines are initialized later, on first use. Then choose the default provider (see
  // DEFAULT_PROVIDER_PARAMETER), and log the choice.
  explicit TtsEngineRegistry(
    rclcpp::Node & node,
    std::chrono::steady_clock::duration retry_interval = DEFAULT_RETRY_INTERVAL);
  // Only the given engines, without pluginlib (for tests). None of them counts as a worker, so
  // there is no fallback if the requested default provider is not among them.
  TtsEngineRegistry(
    rclcpp::Node & node, std::map<std::string, TtsEngineSlot::EnginePtr> engines,
    std::chrono::steady_clock::duration retry_interval = DEFAULT_RETRY_INTERVAL);

  // The engine for a provider name (the default provider for an empty name), or nullptr if
  // there is none
  std::shared_ptr<TtsEngineSlot> find(const std::string & provider) const;
  std::vector<std::string> names() const;
  // The provider used when a request names none, or "" if there is none
  const std::string & default_provider() const {return default_provider_;}

  // The default provider: requested, if it is one of names; else the first of workers in name
  // order. "" if there is none.
  static std::string choose_default_provider(
    const std::string & requested, const std::vector<std::string> & workers,
    const std::vector<std::string> & names);

  // Whether a name is acceptable as a provider name: letters, digits, '-' and '_'
  static bool is_valid_name(const std::string & provider);

private:
  void load_plugins(rclcpp::Node & node, std::chrono::steady_clock::duration retry_interval);
  void load_workers(rclcpp::Node & node, std::chrono::steady_clock::duration retry_interval);
  void load_templates(rclcpp::Node & node, std::chrono::steady_clock::duration retry_interval);
  // Add an engine, unless its name is invalid
  void add(
    const std::string & name, TtsEngineSlot::EnginePtr engine, rclcpp::Node & node,
    std::chrono::steady_clock::duration retry_interval, std::shared_ptr<void> keep_alive);
  void add_engine(
    const std::string & name, TtsEngineSlot::EnginePtr engine, rclcpp::Node & node,
    std::chrono::steady_clock::duration retry_interval, std::shared_ptr<void> keep_alive);

  // Choose default_provider_ from the node's parameter and the workers, and log the choice
  void set_default_provider(rclcpp::Node & node);

  std::map<std::string, std::shared_ptr<TtsEngineSlot>> slots_;
  // Workers that could be found, in name order
  std::vector<std::string> workers_;
  std::string default_provider_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__TTSENGINEREGISTRY_HPP_
