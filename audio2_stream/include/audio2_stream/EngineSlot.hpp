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

#ifndef AUDIO2_STREAM__ENGINESLOT_HPP_
#define AUDIO2_STREAM__ENGINESLOT_HPP_

// Machinery shared by the registries of text-to-speech and speech-to-text engines: one slot per
// engine, which initializes it on first use, retries a failed initialization, and serializes
// use of an engine that is not thread-safe; and helpers for provider names and plugins.

#include <version>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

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

inline int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace detail

// What a kind of engine is called in log messages, and the logger used for it. Specialized for
// each engine interface (TtsEngine, SttEngine) next to its registry.
template<typename Engine>
struct EngineTraits;

// Whether a name is acceptable as a provider name: letters, digits, '-' and '_'
inline bool is_valid_provider_name(const std::string & provider)
{
  return !provider.empty() && std::all_of(provider.begin(), provider.end(), [](unsigned char c) {
             return std::isalnum(c) || c == '-' || c == '_';
           });
}

// One engine of a registry: the engine, whether it has been initialized, and whether a stream
// is using it. Shared by the registry and the streams using the engine, so an engine outlives
// the streams using it even when the registry is destroyed first.
//
// Engine must have initialize(rclcpp::Node &, const std::string &) returning
// std::optional<std::string>, thread_safe() and wake().
//
// Synchronization uses atomics only. Threads wait with std::atomic::wait on wake_seq_, which
// is incremented whenever the slot's state or busy flag changes, and by wake().
template<typename Engine>
class EngineSlot
{
public:
  using EnginePtr = std::unique_ptr<Engine, std::function<void (Engine *)>>;

  // keep_alive is kept until after the engine is destroyed, for the plugin loader that owns the
  // engine's code
  EngineSlot(
    std::string name, EnginePtr engine, rclcpp::Node & node,
    std::chrono::steady_clock::duration retry_interval,
    std::shared_ptr<void> keep_alive = nullptr)
  : keep_alive_(std::move(keep_alive)),
    engine_(std::move(engine)),
    name_(std::move(name)),
    node_(&node),
    retry_interval_(retry_interval)
  {
  }

  // A slot whose engine could not be created, which always reports load_error
  EngineSlot(std::string name, std::string load_error)
  : name_(std::move(name)),
    state_(UNAVAILABLE),
    error_(std::make_shared<const std::string>(std::move(load_error)))
  {
  }

  ~EngineSlot()
  {
    // Destroy the engine while keep_alive_ (its plugin loader) still exists
    engine_.reset();
  }

  EngineSlot(const EngineSlot &) = delete;
  EngineSlot & operator=(const EngineSlot &) = delete;

  const std::string & name() const {return name_;}

  // Initialize the engine on first use, or wait for the thread initializing it. Returns
  // std::nullopt once the engine is ready, or an error message: the initialization error, or
  // a note that stop was set while waiting. A failed initialization is retried once the
  // retry interval has passed since it failed; until then the error is returned at once.
  std::optional<std::string> ensure_ready(const std::atomic<bool> & stop)
  {
    for (;; ) {
      // Read the sequence before the state: a change of state after this increments it, so
      // the wait below cannot miss it
      uint32_t seq = wake_seq_.load();
      uint8_t state = state_.load(std::memory_order_acquire);
      switch (state) {
        case READY:
          return std::nullopt;
        case UNAVAILABLE:
          return error();
        case FAILED:
          if (detail::steady_now_ns() - failed_at_ns_.load() <
            std::chrono::duration_cast<std::chrono::nanoseconds>(retry_interval_).count())
          {
            return error();
          }
          [[fallthrough]];
        case EMPTY:
          // The thread that claims the slot initializes it; others wait for it
          if (state_.compare_exchange_strong(state, INITIALIZING, std::memory_order_acquire)) {
            return initialize_now();
          }
          continue;
        default:  // INITIALIZING
          if (stop.load()) {
            return std::string("stopped while waiting for the engine to initialize");
          }
          wake_seq_.wait(seq);
          continue;
      }
    }
  }

  // The engine. Use only after ensure_ready() has succeeded.
  Engine & engine() {return *engine_;}

  // For diagnostics, from any thread: "not loaded", "loading", "ready", "failed" (to be retried)
  // or "unavailable", and the error of a failed or unavailable engine
  std::string state_name() const
  {
    switch (state_.load(std::memory_order_acquire)) {
      case EMPTY: return "not loaded";
      case INITIALIZING: return "loading";
      case READY: return "ready";
      case FAILED: return "failed";
      default: return "unavailable";
    }
  }
  std::optional<std::string> last_error() const
  {
    const uint8_t state = state_.load(std::memory_order_acquire);
    if (state == FAILED || state == UNAVAILABLE) {
      return error();
    }
    return std::nullopt;
  }

  // Use of the engine by one stream. Unless the engine is thread-safe, waits until no other
  // stream is using it, or until stop is set; converts to false in that case.
  class Use
  {
public:
    Use(EngineSlot & slot, const std::atomic<bool> & stop)
    : slot_(slot)
    {
      if (slot_.engine_->thread_safe()) {
        acquired_ = !stop.load();
        return;
      }
      for (;; ) {
        // As in ensure_ready(), read the sequence first so a release or wake is not missed
        uint32_t seq = slot_.wake_seq_.load();
        if (stop.load()) {
          return;
        }
        if (!slot_.busy_.exchange(true, std::memory_order_acquire)) {
          acquired_ = true;
          holds_busy_ = true;
          return;
        }
        slot_.wake_seq_.wait(seq);
      }
    }

    ~Use()
    {
      if (holds_busy_) {
        slot_.busy_.store(false, std::memory_order_release);
        slot_.bump();
      }
    }

    Use(const Use &) = delete;
    Use & operator=(const Use &) = delete;
    explicit operator bool() const {return acquired_;}

private:
    EngineSlot & slot_;
    bool acquired_ = false;
    bool holds_busy_ = false;
  };

  // Wake threads waiting in ensure_ready() or for a Use, so they check their stop flags, and
  // pass the wake on to the engine. Call after setting a stop flag.
  void wake()
  {
    bump();
    if (engine_) {
      engine_->wake();
    }
  }

private:
  enum State : uint8_t
  {
    EMPTY,         // Not yet initialized
    INITIALIZING,  // A thread is initializing the engine
    READY,
    FAILED,        // Initialization failed; retried after retry_interval_
    UNAVAILABLE,   // The engine could not be created; never retried
  };

  std::optional<std::string> initialize_now()
  {
    const auto & logger = EngineTraits<Engine>::logger();
    const char * kind = EngineTraits<Engine>::KIND;
    RCLCPP_INFO(logger, "Initializing %s engine %s", kind, name_.c_str());
    std::optional<std::string> result;
    try {
      result = engine_->initialize(*node_, name_);
    } catch (const std::exception & e) {
      result = std::string("initialize threw: ") + e.what();
    } catch (...) {
      result = std::string("initialize threw an unknown exception");
    }
    if (result) {
      RCLCPP_ERROR(logger, "%s engine %s failed to initialize: %s",
        capitalized(kind).c_str(), name_.c_str(), result->c_str());
      error_.store(std::make_shared<const std::string>(*result));
      failed_at_ns_.store(detail::steady_now_ns());
      state_.store(FAILED, std::memory_order_release);
    } else {
      RCLCPP_INFO(logger, "%s engine %s is ready", capitalized(kind).c_str(), name_.c_str());
      state_.store(READY, std::memory_order_release);
    }
    bump();
    return result;
  }

  std::string error() const
  {
    auto error = error_.load();
    return error ? *error : std::string("unknown error");
  }

  // Change wake_seq_ and wake all threads waiting on it
  void bump()
  {
    wake_seq_.fetch_add(1);
    wake_seq_.notify_all();
  }

  static std::string capitalized(std::string text)
  {
    if (!text.empty()) {
      text[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(text[0])));
    }
    return text;
  }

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

// The provider to use when a request names none: requested, if it is one of names; otherwise
// the first of fallbacks in name order; "" if there is none.
inline std::string choose_default_provider(
  const std::string & requested, const std::vector<std::string> & fallbacks,
  const std::vector<std::string> & names)
{
  if (std::find(names.begin(), names.end(), requested) != names.end()) {
    return requested;
  }
  return fallbacks.empty() ? "" : *std::min_element(fallbacks.begin(), fallbacks.end());
}

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__ENGINESLOT_HPP_
