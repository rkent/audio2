#include "audio2_stream/TtsEngineRegistry.hpp"

#include <algorithm>
#include <cctype>
#include <exception>
#include <filesystem>
#include <utility>
#include <variant>

#include "HttpTemplateEngine.hpp"
#include "WorkerEngine.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>
#include <nlohmann/json.hpp>
#include <pluginlib/class_loader.hpp>

namespace audio2_stream
{

namespace
{

auto registry_logger = rclcpp::get_logger("audio2_stream/TtsEngineRegistry");

int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

TtsEngineSlot::TtsEngineSlot(
  std::string name, EnginePtr engine, rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval, std::shared_ptr<void> keep_alive)
: keep_alive_(std::move(keep_alive)),
  engine_(std::move(engine)),
  name_(std::move(name)),
  node_(&node),
  retry_interval_(retry_interval)
{
}

TtsEngineSlot::TtsEngineSlot(std::string name, std::string load_error)
: name_(std::move(name)),
  state_(UNAVAILABLE),
  error_(std::make_shared<const std::string>(std::move(load_error)))
{
}

TtsEngineSlot::~TtsEngineSlot()
{
  // Destroy the engine while keep_alive_ (its plugin loader) still exists
  engine_.reset();
}

void TtsEngineSlot::bump()
{
  wake_seq_.fetch_add(1);
  wake_seq_.notify_all();
}

std::string TtsEngineSlot::error() const
{
  auto error = error_.load();
  return error ? *error : std::string("unknown error");
}

std::optional<std::string> TtsEngineSlot::ensure_ready(const std::atomic<bool> & stop)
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
        if (now_ns() - failed_at_ns_.load() <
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

std::optional<std::string> TtsEngineSlot::initialize_now()
{
  RCLCPP_INFO(registry_logger, "Initializing text-to-speech engine %s", name_.c_str());
  std::optional<std::string> result;
  try {
    result = engine_->initialize(*node_, name_);
  } catch (const std::exception & e) {
    result = std::string("initialize threw: ") + e.what();
  } catch (...) {
    result = std::string("initialize threw an unknown exception");
  }
  if (result) {
    RCLCPP_ERROR(registry_logger, "Text-to-speech engine %s failed to initialize: %s",
      name_.c_str(), result->c_str());
    error_.store(std::make_shared<const std::string>(*result));
    failed_at_ns_.store(now_ns());
    state_.store(FAILED, std::memory_order_release);
  } else {
    RCLCPP_INFO(registry_logger, "Text-to-speech engine %s is ready", name_.c_str());
    state_.store(READY, std::memory_order_release);
  }
  bump();
  return result;
}

void TtsEngineSlot::wake()
{
  bump();
  if (engine_) {
    engine_->wake();
  }
}

TtsEngineSlot::Use::Use(TtsEngineSlot & slot, const std::atomic<bool> & stop)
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

TtsEngineSlot::Use::~Use()
{
  if (holds_busy_) {
    slot_.busy_.store(false, std::memory_order_release);
    slot_.bump();
  }
}

bool TtsEngineRegistry::is_valid_name(const std::string & provider)
{
  return !provider.empty() && std::all_of(provider.begin(), provider.end(), [](unsigned char c) {
             return std::isalnum(c) || c == '-' || c == '_';
           });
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
  std::string content, prefix;
  if (!ament_index_cpp::get_resource(TtsEngineRegistry::WORKER_RESOURCE_TYPE, name, content,
    &prefix))
  {
    return std::string("worker resource not found");
  }
  auto json = nlohmann::json::parse(content, nullptr, false);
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
  if (std::find(names.begin(), names.end(), requested) != names.end()) {
    return requested;
  }
  // Workers run locally, needing no server or account. Plugins are not chosen (the built-in
  // "tone" beeps rather than speaks), nor HTTP templates (each needs a server or an API key).
  return workers.empty() ? "" : *std::min_element(workers.begin(), workers.end());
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
    template_dir = std::filesystem::path(
      ament_index_cpp::get_package_share_directory("audio2_stream")) / "templates" / "tts";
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
  std::shared_ptr<pluginlib::ClassLoader<TtsEngine>> loader;
  try {
    loader = std::make_shared<pluginlib::ClassLoader<TtsEngine>>(
      "audio2_stream", "audio2_stream::TtsEngine");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(registry_logger, "Cannot look for text-to-speech engine plugins: %s", e.what());
    return;
  }

  for (const auto & name : loader->getDeclaredClasses()) {
    if (!is_valid_name(name)) {
      add(name, nullptr, node, retry_interval, nullptr);  // Logs why it is ignored
      continue;
    }
    // Every engine is created now, from this thread: pluginlib's loader is not documented as
    // safe to use from several threads, and this keeps the set of engines fixed
    try {
      TtsEngineSlot::EnginePtr engine = loader->createUniqueInstance(name);
      add(name, std::move(engine), node, retry_interval, loader);
      RCLCPP_INFO(registry_logger, "Loaded text-to-speech engine %s", name.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(registry_logger, "Cannot load text-to-speech engine %s: %s", name.c_str(),
        e.what());
      slots_[name] = std::make_shared<TtsEngineSlot>(name,
          std::string("engine could not be loaded: ") + e.what());
    }
  }
}

void TtsEngineRegistry::load_workers(
  rclcpp::Node & node,
  std::chrono::steady_clock::duration retry_interval)
{
  std::map<std::string, std::string> resources;
  try {
    resources = ament_index_cpp::get_resources(WORKER_RESOURCE_TYPE);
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
        "precedence", name.c_str(), prefix.c_str());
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
  for (const auto & [name, slot] : slots_) {
    result.push_back(name);
  }
  return result;
}

}  // namespace audio2_stream
