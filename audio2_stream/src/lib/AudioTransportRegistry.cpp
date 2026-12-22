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

#include "audio2_stream/AudioTransportRegistry.hpp"

#include <exception>
#include <functional>
#include <utility>

#include "RosTransport.hpp"
#include "audio2_stream/EngineSlot.hpp"
#include "pluginlib/class_loader.hpp"

namespace audio2_stream
{

namespace
{

const rclcpp::Logger & transport_logger()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.transport");
  return logger;
}

using Loader = pluginlib::ClassLoader<AudioTransport>;

// A plugin with the loader of its library, which must outlive it
struct Loaded
{
  std::shared_ptr<Loader> loader;
  std::unique_ptr<AudioTransport, std::function<void(AudioTransport *)>> transport;

  ~Loaded()
  {
    transport.reset();  // Before the loader may unload its library
  }
};

}  // namespace

std::string AudioTransportRegistry::declare_transport_parameter(rclcpp::Node & node)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = "How the node sends or receives audio chunks";
  descriptor.additional_constraints =
    "ros (AudioChunk messages on topics), or an installed audio transport plugin, such as memory "
    "(within one process)";
  descriptor.read_only = true;
  return node.declare_parameter<std::string>(TRANSPORT_PARAMETER, ROS_TRANSPORT, descriptor);
}

AudioTransportRegistry::AudioTransportRegistry(rclcpp::Node & node)
: node_(node)
{
  add(ROS_TRANSPORT, std::make_shared<RosTransport>());
  std::shared_ptr<Loader> loader;
  try {
    loader = std::make_shared<Loader>("audio2_stream", BASE_CLASS);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(transport_logger(), "Cannot look for audio transport plugins: %s", e.what());
    return;
  }
  // Every transport is created now, from this thread: pluginlib's loader is not documented as
  // safe to use from several threads
  for (const auto & name : loader->getDeclaredClasses()) {
    if (name == ROS_TRANSPORT) {
      RCLCPP_WARN(transport_logger(), "Ignoring the audio transport plugin %s: the built-in "
        "transport of that name takes precedence", name.c_str());
      continue;
    }
    try {
      auto loaded = std::make_shared<Loaded>();
      loaded->loader = loader;
      loaded->transport = loader->createUniqueInstance(name);
      AudioTransport * raw = loaded->transport.get();
      add(name, std::shared_ptr<AudioTransport>(std::move(loaded), raw));
      RCLCPP_DEBUG(transport_logger(), "Loaded audio transport %s", name.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(transport_logger(), "Cannot load audio transport %s: %s", name.c_str(),
        e.what());
      entries_[name].load_error = std::string("transport could not be loaded: ") + e.what();
    }
  }
}

AudioTransportRegistry::AudioTransportRegistry(
  rclcpp::Node & node,
  std::map<std::string, std::shared_ptr<AudioTransport>> transports)
: node_(node)
{
  for (auto & [name, transport] : transports) {
    add(name, std::move(transport));
  }
}

void AudioTransportRegistry::add(
  const std::string & name, std::shared_ptr<AudioTransport> transport)
{
  if (!is_valid_provider_name(name)) {
    RCLCPP_WARN(transport_logger(), "Ignoring audio transport with invalid name '%s'",
      name.c_str());
    return;
  }
  entries_[name].transport = std::move(transport);
}

std::shared_ptr<AudioTransport> AudioTransportRegistry::get(
  const std::string & name,
  std::string & error)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto found = entries_.find(name);
  if (found == entries_.end()) {
    error = "audio transport " + name + " is not installed";
    return nullptr;
  }
  Entry & entry = found->second;
  if (!entry.transport) {
    error = "audio transport " + name + ": " + entry.load_error;
    return nullptr;
  }
  if (!entry.initialized) {
    if (auto err = entry.transport->initialize(node_, name)) {
      error = "audio transport " + name + " cannot start: " + *err;
      return nullptr;
    }
    entry.initialized = true;
    RCLCPP_INFO(transport_logger(), "Audio transport %s is ready", name.c_str());
  }
  return entry.transport;
}

std::vector<std::string> AudioTransportRegistry::names() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> result;
  result.reserve(entries_.size());
  for (const auto & [name, entry] : entries_) {
    result.push_back(name);
  }
  return result;
}

}  // namespace audio2_stream
