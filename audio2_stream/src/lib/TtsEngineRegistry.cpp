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

#include "audio2_stream/TtsEngineRegistry.hpp"

#include <algorithm>
#include <cctype>
#include <exception>
#include <filesystem>
#include <utility>
#include <variant>

#include "HttpTemplateEngine.hpp"
#include "WorkerEngine.hpp"
#include "engine_plugins.hpp"
#include "audio2_stream/ament_index.hpp"

#include <nlohmann/json.hpp>

namespace audio2_stream
{

namespace
{

const rclcpp::Logger & registry_logger = EngineTraits<TtsEngine>::logger();

}  // namespace

bool TtsEngineRegistry::is_valid_name(const std::string & provider)
{
  return is_valid_provider_name(provider);
}

void TtsEngineRegistry::add(
  const std::string & name, TtsEngineSlot::EnginePtr engine, rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval, std::shared_ptr<void> keep_alive)
{
  if (!is_valid_name(name)) {
    RCLCPP_WARN(registry_logger, "Ignoring text-to-speech engine with invalid provider name '%s'",
      name.c_str());
    return;
  }
  add_engine(name, std::move(engine), node, retry_interval, std::move(keep_alive));
}

void TtsEngineRegistry::add_engine(
  const std::string & name, TtsEngineSlot::EnginePtr engine, rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval, std::shared_ptr<void> keep_alive)
{
  slots_[name] = std::make_shared<TtsEngineSlot>(name, std::move(engine), node, retry_interval,
      std::move(keep_alive));
}

TtsEngineRegistry::TtsEngineRegistry(
  rclcpp::Node & node, std::map<std::string, TtsEngineSlot::EnginePtr> engines,
  std::chrono::steady_clock::duration retry_interval)
{
  for (auto & [name, engine] : engines) {
    add(name, std::move(engine), node, retry_interval, nullptr);
  }
  set_default_provider(node);
}

namespace
{

// The worker command registered under name in the ament index, or an error message
std::variant<std::vector<std::string>, std::string> worker_command(const std::string & name)
{
  auto resource = ament_index::get_resource(TtsEngineRegistry::WORKER_RESOURCE_TYPE, name);
  if (!resource) {
    return std::string("worker resource not found");
  }
  const std::string prefix = resource->prefix.string();
  auto json = nlohmann::json::parse(resource->contents, nullptr, false);
  if (!json.is_object() || !json.contains("executable") || !json["executable"].is_string()) {
    return std::string("worker resource in ") + prefix +
           " is not a JSON object with an \"executable\" string";
  }
  std::filesystem::path executable = json["executable"].get<std::string>();
  if (executable.is_relative()) {
    executable = std::filesystem::path(prefix) / executable;
  }
#ifdef _WIN32
  // Python entry points are installed as .exe launchers on Windows
  if (!std::filesystem::exists(executable) && executable.extension().empty()) {
    executable += ".exe";
  }
#endif
  if (!std::filesystem::exists(executable)) {
    return "worker executable " + executable.string() + " does not exist";
  }
  std::vector<std::string> argv{executable.string()};
  if (auto it = json.find("args"); it != json.end()) {
    if (!it->is_array()) {
      return std::string("worker resource \"args\" is not an array");
    }
    for (const auto & arg : *it) {
      if (!arg.is_string()) {
        return std::string("worker resource \"args\" holds a value that is not a string");
      }
      argv.push_back(arg.get<std::string>());
    }
  }
  return argv;
}

}  // namespace

TtsEngineRegistry::TtsEngineRegistry(
  rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval)
{
  // In order of precedence: a later source does not replace a name an earlier one provides
  load_plugins(node, retry_interval);
  load_workers(node, retry_interval);
  load_templates(node, retry_interval);
  set_default_provider(node);
}

std::string TtsEngineRegistry::choose_default_provider(
  const std::string & requested, const std::vector<std::string> & workers,
  const std::vector<std::string> & names)
{
  // Used when the requested provider (by default flite) is missing. Workers run locally, needing
  // no server or account. Plugins are not chosen (the built-in "tone" beeps rather than speaks),
  // nor HTTP templates (each needs a server or an API key).
  return audio2_stream::choose_default_provider(requested, workers, names);
}

void TtsEngineRegistry::set_default_provider(rclcpp::Node & node)
{
  std::string requested = DEFAULT_PROVIDER;
  if (node.has_parameter(DEFAULT_PROVIDER_PARAMETER)) {
    requested = node.get_parameter(DEFAULT_PROVIDER_PARAMETER).as_string();
  }
  default_provider_ = choose_default_provider(requested, workers_, names());
  if (!default_provider_.empty() && default_provider_ == requested) {
    RCLCPP_INFO(registry_logger, "Default text-to-speech provider: %s", requested.c_str());
    return;
  }
  // The requested provider is not set, or not installed
  std::string installed;
  for (const auto & name : names()) {
    installed += (installed.empty() ? "" : ", ") + name;
  }
  const std::string why = requested.empty() ?
    std::string("The tts_default_provider parameter is empty") :
    "The default text-to-speech provider " + requested + " (parameter tts_default_provider) "
    "is not installed";
  if (!default_provider_.empty()) {
    RCLCPP_WARN(registry_logger,
      "%s, so the first installed worker, %s, is used instead. Installed providers: %s",
      why.c_str(), default_provider_.c_str(), installed.c_str());
  } else {
    RCLCPP_ERROR(registry_logger,
      "%s, and no worker is installed to use instead, so requests that name no provider will "
      "fail. Install a worker package (such as audio2_piper_tts), or set the "
      "tts_default_provider parameter. Installed providers: %s",
      why.c_str(), installed.empty() ? "none" : installed.c_str());
  }
}

void TtsEngineRegistry::load_templates(
  rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval)
{
  std::filesystem::path template_dir;
  try {
    template_dir = ament_index::package_share_path("audio2_stream") / "templates" / "tts";
  } catch (const std::exception & e) {
    RCLCPP_ERROR(registry_logger, "Cannot find text-to-speech templates: %s", e.what());
    return;
  }
  std::error_code error;
  for (const auto & entry : std::filesystem::directory_iterator(template_dir, error)) {
    if (entry.path().extension() != ".json") {
      continue;
    }
    std::string name = entry.path().stem().string();
    if (slots_.contains(name)) {
      RCLCPP_WARN(registry_logger,
        "Text-to-speech engine %s takes precedence over the template of the same name",
        name.c_str());
      continue;
    }
    if (!is_valid_name(name)) {
      RCLCPP_WARN(registry_logger, "Ignoring text-to-speech template with invalid name %s",
        entry.path().string().c_str());
      continue;
    }
    add_engine(name, TtsEngineSlot::EnginePtr(new HttpTemplateEngine(entry.path()),
      [](TtsEngine * e) {delete e;}), node, retry_interval, nullptr);
  }
}

void TtsEngineRegistry::load_plugins(
  rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval)
{
  detail::load_engine_plugins<TtsEngine>("audio2_stream::TtsEngine",
    [&](const std::string & name, TtsEngineSlot::EnginePtr engine,
    std::shared_ptr<void> loader) {
      // A null engine has an invalid name; add() logs why it is ignored
      add(name, std::move(engine), node, retry_interval, std::move(loader));
    },
    [&](const std::string & name, const std::string & error) {
      slots_[name] = std::make_shared<TtsEngineSlot>(name, error);
    });
}

void TtsEngineRegistry::load_workers(
  rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval)
{
  std::map<std::string, std::filesystem::path> resources;
  try {
    resources = ament_index::get_resources(WORKER_RESOURCE_TYPE);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(registry_logger, "Cannot look for text-to-speech workers: %s", e.what());
    return;
  }
  for (const auto & [name, prefix] : resources) {
    if (!is_valid_name(name)) {
      add(name, nullptr, node, retry_interval, nullptr);  // Logs why it is ignored
      continue;
    }
    if (slots_.contains(name)) {
      RCLCPP_WARN(registry_logger,
        "Ignoring text-to-speech worker %s from %s: an engine plugin of that name takes "
        "precedence", name.c_str(), prefix.string().c_str());
      continue;
    }
    auto command = worker_command(name);
    if (auto * error = std::get_if<std::string>(&command)) {
      RCLCPP_ERROR(registry_logger, "Cannot use text-to-speech worker %s: %s", name.c_str(),
        error->c_str());
      slots_[name] = std::make_shared<TtsEngineSlot>(name, "worker unavailable: " + *error);
      continue;
    }
    auto & argv = std::get<std::vector<std::string>>(command);
    RCLCPP_INFO(registry_logger, "Found text-to-speech worker %s: %s", name.c_str(),
      argv[0].c_str());
    add(name, TtsEngineSlot::EnginePtr(new WorkerEngine(argv), [](TtsEngine * e) {delete e;}),
      node, retry_interval, nullptr);
    workers_.push_back(name);
  }
}

std::shared_ptr<TtsEngineSlot> TtsEngineRegistry::find(const std::string & provider) const
{
  if (provider.empty() && default_provider_.empty()) {
    return nullptr;
  }
  auto it = slots_.find(provider.empty() ? default_provider_ : provider);
  return it == slots_.end() ? nullptr : it->second;
}

std::vector<std::string> TtsEngineRegistry::names() const
{
  std::vector<std::string> result;
  result.reserve(slots_.size());
  for (const auto & [name, slot] : slots_) {
    result.push_back(name);
  }
  return result;
}

}  // namespace audio2_stream
