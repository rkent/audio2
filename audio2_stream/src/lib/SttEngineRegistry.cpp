#include "audio2_stream/SttEngineRegistry.hpp"

#include <utility>

#include "engine_plugins.hpp"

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
  set_default_provider(node);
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
    if (name != TEST_PROVIDER) {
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
