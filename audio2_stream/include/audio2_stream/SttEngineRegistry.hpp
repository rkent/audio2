#ifndef AUDIO2_STREAM_STTENGINEREGISTRY_HPP
#define AUDIO2_STREAM_STTENGINEREGISTRY_HPP

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "audio2_stream/EngineSlot.hpp"
#include "audio2_stream/SttEngine.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// Log text and logger for speech-to-text engines
template<>
struct EngineTraits<SttEngine>
{
  static constexpr const char * KIND = "speech-to-text";
  static const rclcpp::Logger & logger()
  {
    static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.stt.registry");
    return logger;
  }
};

// One engine of the registry (see EngineSlot)
using SttEngineSlot = EngineSlot<SttEngine>;

// The speech-to-text engines available to audio2_stt_node, by provider name. The set of engines
// is fixed when the registry is constructed, so lookups need no locking.
//
// Engines come from pluginlib plugins of audio2_stream::SttEngine. Other sources, such as
// worker programs or HTTP services as for text-to-speech, would be added here, after the
// plugins in order of precedence.
class AUDIO2_STREAM_PUBLIC SttEngineRegistry
{
public:
  static constexpr std::chrono::seconds DEFAULT_RETRY_INTERVAL{10};
  // Provider used when none is named, unless DEFAULT_PROVIDER_PARAMETER says otherwise. It is
  // not built in: the audio2_whisper_stt package installs a plugin of that name.
  static constexpr const char * DEFAULT_PROVIDER = "whisper";
  // Node parameter (a string) naming the provider used when none is named. If the node does
  // not declare it, DEFAULT_PROVIDER is used. If it is empty or names a provider that is not
  // installed, a warning is logged and the first installed engine in name order, other than
  // TEST_PROVIDER, is used.
  static constexpr const char * DEFAULT_PROVIDER_PARAMETER = "stt_default_provider";
  // The built-in engine, which reports bursts of sound rather than words. It is never chosen as
  // a fallback.
  static constexpr const char * TEST_PROVIDER = "level";

  // Construct every engine plugin. Engines are initialized later, on first use. Then choose
  // the default provider (see DEFAULT_PROVIDER_PARAMETER), and log the choice.
  explicit SttEngineRegistry(
    rclcpp::Node & node,
    std::chrono::steady_clock::duration retry_interval = DEFAULT_RETRY_INTERVAL);
  // Only the given engines, without pluginlib (for tests)
  SttEngineRegistry(
    rclcpp::Node & node, std::map<std::string, SttEngineSlot::EnginePtr> engines,
    std::chrono::steady_clock::duration retry_interval = DEFAULT_RETRY_INTERVAL);

  // The engine for a provider name (the default provider for an empty name), or nullptr if
  // there is none
  std::shared_ptr<SttEngineSlot> find(const std::string & provider) const;
  std::vector<std::string> names() const;
  // The provider used when none is named, or "" if there is none
  const std::string & default_provider() const {return default_provider_;}

private:
  // Add an engine, unless its name is invalid
  void add(
    const std::string & name, SttEngineSlot::EnginePtr engine, rclcpp::Node & node,
    std::chrono::steady_clock::duration retry_interval, std::shared_ptr<void> keep_alive);
  // Choose default_provider_ from the node's parameter and the engines, and log the choice
  void set_default_provider(rclcpp::Node & node);

  std::map<std::string, std::shared_ptr<SttEngineSlot>> slots_;
  std::string default_provider_;
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM_STTENGINEREGISTRY_HPP
