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

#ifndef LIB__ENGINE_PLUGINS_HPP_
#define LIB__ENGINE_PLUGINS_HPP_

// Internal to the audio2_stream library; not installed. Loading of engine plugins with
// pluginlib, shared by the text-to-speech and speech-to-text registries.

#include <exception>
#include <functional>
#include <memory>
#include <utility>
#include <string>

#include "audio2_stream/EngineSlot.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream::detail
{

// Create every plugin of base class base_class (such as "audio2_stream::TtsEngine") declared for
// package audio2_stream. For each, calls on_engine(name, engine, loader), where loader must be
// kept until the engine is destroyed; or on_error(name, message) if it could not be created.
// Names that are not valid provider names are passed to on_engine with a null engine, so the
// caller can log why they are ignored.
template<typename Engine>
void load_engine_plugins(
  const std::string & base_class,
  const std::function<void(const std::string &, typename EngineSlot<Engine>::EnginePtr,
  std::shared_ptr<void>)> & on_engine,
  const std::function<void(const std::string &, const std::string &)> & on_error)
{
  const auto & logger = EngineTraits<Engine>::logger();
  const char * kind = EngineTraits<Engine>::KIND;
  std::shared_ptr<pluginlib::ClassLoader<Engine>> loader;
  try {
    loader = std::make_shared<pluginlib::ClassLoader<Engine>>("audio2_stream", base_class);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "Cannot look for %s engine plugins: %s", kind, e.what());
    return;
  }

  for (const auto & name : loader->getDeclaredClasses()) {
    if (!is_valid_provider_name(name)) {
      on_engine(name, nullptr, nullptr);
      continue;
    }
    // Every engine is created now, from this thread: pluginlib's loader is not documented as
    // safe to use from several threads, and this keeps the set of engines fixed
    try {
      typename EngineSlot<Engine>::EnginePtr engine = loader->createUniqueInstance(name);
      on_engine(name, std::move(engine), loader);
      RCLCPP_INFO(logger, "Loaded %s engine %s", kind, name.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger, "Cannot load %s engine %s: %s", kind, name.c_str(), e.what());
      on_error(name, std::string("engine could not be loaded: ") + e.what());
    }
  }
}

}  // namespace audio2_stream::detail

#endif  // LIB__ENGINE_PLUGINS_HPP_
