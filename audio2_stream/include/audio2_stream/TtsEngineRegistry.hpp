#ifndef AUDIO2_STREAM_TTSENGINEREGISTRY_HPP
#define AUDIO2_STREAM_TTSENGINEREGISTRY_HPP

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
#include <version>

#include "audio2_stream/TtsEngine.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

namespace detail
{

// A shared_ptr that threads load and store atomically: std::atomic<std::shared_ptr> where the
// standard library has it; otherwise (GCC 11, Ubuntu 22.04) the older atomic functions for
// shared_ptr, which C++20 deprecates.
template<typename T>
class AtomicSharedPtr
{
public:
  AtomicSharedPtr() = default;
  explicit AtomicSharedPtr(std::shared_ptr<T> value)
  : ptr_(std::move(value)) {}

#ifdef __cpp_lib_atomic_shared_ptr
  std::shared_ptr<T> load() const {return ptr_.load();}
  void store(std::shared_ptr<T> value) {ptr_.store(std::move(value));}

private:
  std::atomic<std::shared_ptr<T>> ptr_;
#else
  std::shared_ptr<T> load() const {return std::atomic_load(&ptr_);}
  void store(std::shared_ptr<T> value) {std::atomic_store(&ptr_, std::move(value));}

private:
  std::shared_ptr<T> ptr_;
#endif
};

}  // namespace detail

// One engine of the registry: the engine, whether it has been initialized, and whether a
// stream is using it. Shared by the registry and the streams using the engine, so an engine
// outlives the streams using it even when the registry is destroyed first.
//
// Synchronization uses atomics only. Threads wait with std::atomic::wait on wake_seq_, which
// is incremented whenever the slot's state or busy flag changes, and by wake().
class AUDIO2_STREAM_PUBLIC TtsEngineSlot
{
public:
  using EnginePtr = std::unique_ptr<TtsEngine, std::function<void (TtsEngine *)>>;

  // keep_alive is kept until after the engine is destroyed, for the plugin loader that owns the
  // engine's code
  TtsEngineSlot(
    std::string name, EnginePtr engine, rclcpp::Node & node,
    std::chrono::steady_clock::duration retry_interval,
    std::shared_ptr<void> keep_alive = nullptr);
  // A slot whose engine could not be created, which always reports load_error
  TtsEngineSlot(std::string name, std::string load_error);
  ~TtsEngineSlot();

  TtsEngineSlot(const TtsEngineSlot &) = delete;
  TtsEngineSlot & operator=(const TtsEngineSlot &) = delete;

  const std::string & name() const {return name_;}

  // Initialize the engine on first use, or wait for the thread initializing it. Returns
  // std::nullopt once the engine is ready, or an error message: the initialization error, or
  // a note that stop was set while waiting. A failed initialization is retried once the
  // retry interval has passed since it failed; until then the error is returned at once.
  std::optional<std::string> ensure_ready(const std::atomic<bool> & stop);

  // The engine. Use only after ensure_ready() has succeeded.
  TtsEngine & engine() {return *engine_;}

  // Use of the engine by one stream. Unless the engine is thread-safe, waits until no other
  // stream is using it, or until stop is set; converts to false in that case.
  class AUDIO2_STREAM_PUBLIC Use
  {
public:
    Use(TtsEngineSlot & slot, const std::atomic<bool> & stop);
    ~Use();
    Use(const Use &) = delete;
    Use & operator=(const Use &) = delete;
    explicit operator bool() const {return acquired_;}

private:
    TtsEngineSlot & slot_;
    bool acquired_ = false;
    bool holds_busy_ = false;
  };

  // Wake threads waiting in ensure_ready() or for a Use, so they check their stop flags, and
  // pass the wake on to the engine. Call after setting a stop flag.
  void wake();

private:
  enum State : uint8_t
  {
    EMPTY,         // Not yet initialized
    INITIALIZING,  // A thread is initializing the engine
    READY,
    FAILED,        // Initialization failed; retried after retry_interval_
    UNAVAILABLE,   // The engine could not be created; never retried
  };

  std::optional<std::string> initialize_now();
  std::string error() const;
  // Change wake_seq_ and wake all threads waiting on it
  void bump();

  // Declared first so it is destroyed last, after the engine
  std::shared_ptr<void> keep_alive_;
  EnginePtr engine_;
  std::string name_;
  rclcpp::Node * node_ = nullptr;
  std::chrono::steady_clock::duration retry_interval_{};
  std::atomic<uint8_t> state_{EMPTY};
  // Error of the last failed initialization, or why the engine could not be created
  detail::AtomicSharedPtr<const std::string> error_;
  // When initialization last failed, as steady_clock nanoseconds since its epoch
  std::atomic<int64_t> failed_at_ns_{0};
  // A stream is using the engine (only for engines that are not thread-safe)
  std::atomic<bool> busy_{false};
  std::atomic<uint32_t> wake_seq_{0};
};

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
  // It is not built in: the audio2_piper_tts package registers a worker of that name.
  static constexpr const char * DEFAULT_PROVIDER = "piper";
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

#endif  // AUDIO2_STREAM_TTSENGINEREGISTRY_HPP
