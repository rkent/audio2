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

// The text-to-speech engines of a node that speaks TtsRequests: audio2_play_node, which plays
// the speech, and audio2_tts_node, which sends it through an audio transport
#ifndef NODES__NODE_TTS_HPP_
#define NODES__NODE_TTS_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "audio2_stream/AudioStream.hpp"
#include "audio2_stream/TtsEngineRegistry.hpp"
#include "audio2_stream_msgs/msg/tts_provider.hpp"

namespace audio2_stream
{

class NodeTtsEngines
{
public:
  // Declare the node's text-to-speech parameters (tts_preload, tts_default_provider and
  // tts_worker_start_timeout), construct the engines, and start initializing those of
  // tts_preload in a separate thread
  explicit NodeTtsEngines(rclcpp::Node & node)
  : logger_(node.get_logger())
  {
    auto param_desc = rcl_interfaces::msg::ParameterDescriptor();
    param_desc.description = "Text-to-speech engines to initialize at startup";
    param_desc.additional_constraints =
      "Provider names of engine plugins. Other engines are initialized on first use.";
    param_desc.read_only = true;
    node.declare_parameter<std::vector<std::string>>("tts_preload", std::vector<std::string>{},
      param_desc);

    param_desc.description = "Text-to-speech provider for requests that name none";
    param_desc.additional_constraints =
      "A provider name. If it is empty or not installed, a warning is logged and the first "
      "installed worker in name order (such as espeak) is used.";
    param_desc.read_only = true;
    node.declare_parameter<std::string>(
      TtsEngineRegistry::DEFAULT_PROVIDER_PARAMETER, TtsEngineRegistry::DEFAULT_PROVIDER,
      param_desc);

    param_desc.description = "Seconds a text-to-speech worker may take to start";
    param_desc.additional_constraints =
      "Time from starting a worker program until it reports it is ready (its models loaded).";
    param_desc.read_only = true;
    node.declare_parameter<double>("tts_worker_start_timeout", 60.0, param_desc);

    // Engine plugins, constructed now and initialized on first use. The parameters above are
    // declared first: the registry and its engines read them.
    registry_ = std::make_unique<TtsEngineRegistry>(node);
    preload(node.get_parameter("tts_preload").as_string_array());
  }

  ~NodeTtsEngines()
  {
    if (preload_thread_) {
      // An engine's initialize() cannot be interrupted, but waits for one can
      preload_stop_.store(true);
      for (const auto & name : registry_->names()) {
        registry_->find(name)->wake();
      }
      preload_thread_->join();
    }
  }

  NodeTtsEngines(const NodeTtsEngines &) = delete;
  NodeTtsEngines & operator=(const NodeTtsEngines &) = delete;

  // A source that speaks text with the provider's engine, or nullptr with error set. Bad
  // requests are rejected here, before a stream is made, so that they do not affect other
  // streams (for example, by cancelling them).
  std::unique_ptr<TtsSource> make_source(
    const std::string & text, const audio2_stream_msgs::msg::TtsProvider & provider,
    std::string & error) const
  {
    const std::string & name = provider.name;
    if (text.empty()) {
      error = "TTS text cannot be empty";
      return nullptr;
    }
    if (!name.empty() && !TtsEngineRegistry::is_valid_name(name)) {
      error = "Invalid TTS provider name: " + name;
      return nullptr;
    }
    auto slot = registry_->find(name);
    if (!slot && name.empty()) {
      error = "The TTS request names no provider, and there is no default provider: name one, "
        "or see the tts_default_provider parameter";
      return nullptr;
    }
    if (!slot) {
      error = "Unsupported TTS provider " + name;
      return nullptr;
    }
    return std::make_unique<TtsSource>(
      TtsParams{text, provider.voice, provider.model, provider.format}, slot);
  }

  // A stream description for a request's text
  static std::string description(const std::string & text)
  {
    return std::string("tts request with text ") + text.substr(0, 20) + "...";
  }

  const TtsEngineRegistry & registry() const {return *registry_;}

private:
  // Initialize engines in a separate thread, since loading models can take a while
  void preload(const std::vector<std::string> & names)
  {
    if (names.empty()) {
      return;
    }
    std::vector<std::shared_ptr<TtsEngineSlot>> slots;
    for (const auto & name : names) {
      if (auto slot = registry_->find(name)) {
        slots.push_back(slot);
      } else {
        RCLCPP_WARN(logger_, "Cannot preload text-to-speech engine %s: no such engine",
          name.c_str());
      }
    }
    preload_thread_ = std::make_unique<std::jthread>([this, slots]() {
          for (const auto & slot : slots) {
            if (preload_stop_.load()) {
              return;
            }
            // ensure_ready() logs the result
            slot->ensure_ready(preload_stop_);
          }
        });
  }

  rclcpp::Logger logger_;
  std::unique_ptr<TtsEngineRegistry> registry_;
  std::atomic<bool> preload_stop_{false};
  std::unique_ptr<std::jthread> preload_thread_;
};

}  // namespace audio2_stream

#endif  // NODES__NODE_TTS_HPP_
