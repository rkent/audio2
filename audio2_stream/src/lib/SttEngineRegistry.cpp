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

#include "audio2_stream/SttEngineRegistry.hpp"

#include <algorithm>
#include <exception>
#include <filesystem>
#include <utility>

#include "audio2_stream/ament_index.hpp"
#include "engine_plugins.hpp"
#include "HttpSttEngine.hpp"

namespace audio2_stream
{

namespace
{

const rclcpp::Logger & registry_logger = EngineTraits<SttEngine>::logger();

}  // namespace

SttEngineRegistry::SttEngineRegistry(
  rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval)
{
  detail::load_engine_plugins<SttEngine>("audio2_stream::SttEngine",
    [&](const std::string & name, SttEngineSlot::EnginePtr engine,
    std::shared_ptr<void> loader) {
      // A null engine has an invalid name; add() logs why it is ignored
      add(name, std::move(engine), node, retry_interval, std::move(loader));
    },
    [&](const std::string & name, const std::string & error) {
      slots_[name] = std::make_shared<SttEngineSlot>(name, error);
    });
  load_templates(node, retry_interval);
  set_default_provider(node);
}

void SttEngineRegistry::load_templates(
  rclcpp::Node & node, std::chrono::steady_clock::duration retry_interval)
{
  std::filesystem::path template_dir;
  try {
    template_dir = ament_index::package_share_path("audio2_stream") / "templates" / "stt";
  } catch (const std::exception & e) {
    RCLCPP_ERROR(registry_logger, "Cannot find speech-to-text templates: %s", e.what());
    return;
  }
  std::error_code error;
  for (const auto & entry : std::filesystem::directory_iterator(template_dir, error)) {
    if (entry.path().extension() != ".json") {
      continue;
    }
    const std::string name = entry.path().stem().string();
    if (slots_.contains(name)) {
      RCLCPP_WARN(registry_logger,
        "Speech-to-text engine %s takes precedence over the template of the same name",
        name.c_str());
      continue;
    }
    if (!is_valid_provider_name(name)) {
      RCLCPP_WARN(registry_logger, "Ignoring speech-to-text template with invalid name %s",
        entry.path().string().c_str());
      continue;
    }
    add(name, SttEngineSlot::EnginePtr(new HttpSttEngine(entry.path()),
      [](SttEngine * e) {delete e;}), node, retry_interval, nullptr);
    templates_.push_back(name);
  }
}

SttEngineRegistry::SttEngineRegistry(
  rclcpp::Node & node, std::map<std::string, SttEngineSlot::EnginePtr> engines,
  std::chrono::steady_clock::duration retry_interval)
{
  for (auto & [name, engine] : engines) {
    add(name, std::move(engine), node, retry_interval, nullptr);
  }
  set_default_provider(node);
}

void SttEngineRegistry::add(
  const std::string & name, SttEngineSlot::EnginePtr engine, rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval, std::shared_ptr<void> keep_alive)
{
  if (!is_valid_provider_name(name)) {
    RCLCPP_WARN(registry_logger, "Ignoring speech-to-text engine with invalid provider name '%s'",
      name.c_str());
    return;
  }
  slots_[name] = std::make_shared<SttEngineSlot>(name, std::move(engine), node, retry_interval,
      std::move(keep_alive));
}

void SttEngineRegistry::set_default_provider(rclcpp::Node & node)
{
  std::string requested = DEFAULT_PROVIDER;
  if (node.has_parameter(DEFAULT_PROVIDER_PARAMETER)) {
    requested = node.get_parameter(DEFAULT_PROVIDER_PARAMETER).as_string();
  }
  const auto all = names();
  std::vector<std::string> fallbacks;
  for (const auto & name : all) {
    if (name != TEST_PROVIDER &&
      std::find(templates_.begin(), templates_.end(), name) == templates_.end())
    {
      fallbacks.push_back(name);
    }
  }
  default_provider_ = choose_default_provider(requested, fallbacks, all);
  if (!default_provider_.empty() && default_provider_ == requested) {
    RCLCPP_INFO(registry_logger, "Default speech-to-text provider: %s", requested.c_str());
    return;
  }
  std::string installed;
  for (const auto & name : all) {
    installed += (installed.empty() ? "" : ", ") + name;
  }
  const std::string why = requested.empty() ?
    std::string("The stt_default_provider parameter is empty") :
    "The speech-to-text provider " + requested + " (parameter stt_default_provider) is not "
    "installed";
  if (!default_provider_.empty()) {
    RCLCPP_WARN(registry_logger, "%s, so %s is used instead. Installed providers: %s",
      why.c_str(), default_provider_.c_str(), installed.c_str());
  } else {
    RCLCPP_ERROR(registry_logger,
      "%s, and no other speech-to-text engine is installed to use instead. Install one (such as "
      "audio2_whisper_stt), or set the stt_default_provider parameter. Installed providers: %s",
      why.c_str(), installed.empty() ? "none" : installed.c_str());
  }
}

std::shared_ptr<SttEngineSlot> SttEngineRegistry::find(const std::string & provider) const
{
  if (provider.empty() && default_provider_.empty()) {
    return nullptr;
  }
  auto it = slots_.find(provider.empty() ? default_provider_ : provider);
  return it == slots_.end() ? nullptr : it->second;
}

std::vector<std::string> SttEngineRegistry::names() const
{
  std::vector<std::string> result;
  result.reserve(slots_.size());
  for (const auto & [name, slot] : slots_) {
    result.push_back(name);
  }
  return result;
}

}  // namespace audio2_stream
