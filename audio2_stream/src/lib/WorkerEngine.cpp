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

#include "WorkerEngine.hpp"

#include <algorithm>
#include <utility>

#include "format.hpp"
#include "nlohmann/json.hpp"

namespace audio2_stream
{

namespace
{

using Clock = std::chrono::steady_clock;

uint32_t read_le32(const uint8_t * bytes)
{
  return static_cast<uint32_t>(bytes[0]) | static_cast<uint32_t>(bytes[1]) << 8 |
         static_cast<uint32_t>(bytes[2]) << 16 | static_cast<uint32_t>(bytes[3]) << 24;
}

nlohmann::json parse_json(const std::vector<uint8_t> & payload)
{
  return nlohmann::json::parse(payload.begin(), payload.end(), nullptr, false);
}

std::optional<TtsSampleFormat> sample_format_from_name(const std::string & name)
{
  if (name == "s16") {
    return TtsSampleFormat::S16;
  } else if (name == "s32") {
    return TtsSampleFormat::S32;
  } else if (name == "f32") {
    return TtsSampleFormat::F32;
  }
  return std::nullopt;
}

std::size_t sample_bytes(TtsSampleFormat format)
{
  return format == TtsSampleFormat::S16 ? 2 : 4;
}

// A JSON string member, or empty if it is missing or not a string
std::string string_member(const nlohmann::json & object, const char * key)
{
  auto it = object.find(key);
  return it != object.end() && it->is_string() ? it->get<std::string>() : std::string();
}

}  // namespace

WorkerEngine::WorkerEngine(
  std::vector<std::string> argv,
  std::optional<std::chrono::milliseconds> start_timeout)
: argv_(std::move(argv)),
  start_timeout_(start_timeout),
  logger_(rclcpp::get_logger("audio2_stream.tts.worker"))
{
}

WorkerEngine::~WorkerEngine()
{
  stop_worker();
}

void WorkerEngine::bump()
{
  wake_seq_.fetch_add(1);
  wake_seq_.notify_all();
}

void WorkerEngine::wake()
{
  bump();
}

bool WorkerEngine::send(const std::string & json_line)
{
  return process_ && process_->write(json_line.data(), json_line.size());
}

std::optional<std::string> WorkerEngine::initialize(rclcpp::Node & node, const std::string & name)
{
  name_ = name;
  logger_ = rclcpp::get_logger("audio2_stream.tts.worker." + name);
  if (!start_timeout_ && node.has_parameter("tts_worker_start_timeout")) {
    double seconds = node.get_parameter("tts_worker_start_timeout").as_double();
    start_timeout_ = std::chrono::milliseconds(static_cast<int64_t>(seconds * 1000));
  }
  return start_worker();
}

void WorkerEngine::read_frames()
{
  auto read_exact = [this](void * buffer, std::size_t size) {
      auto * bytes = static_cast<uint8_t *>(buffer);
      std::size_t done = 0;
      while (done < size) {
        long n = process_->read(bytes + done, size - done);
        if (n <= 0) {
          return false;
        }
        done += static_cast<std::size_t>(n);
      }
      return true;
    };

  uint8_t header[5];
  while (read_exact(header, sizeof(header))) {
    uint32_t length = read_le32(header + 1);
    if (length > MAX_PAYLOAD) {
      RCLCPP_ERROR(logger_, "Worker %s sent a frame of %u bytes, more than the limit; "
        "ignoring the rest of its output", name_.c_str(), length);
      break;
    }
    Frame frame{static_cast<char>(header[0]), std::vector<uint8_t>(length)};
    if (length > 0 && !read_exact(frame.payload.data(), length)) {
      break;
    }
    // Wait for room in the queue. Once stopping, frames are discarded, but reading continues
    // so the worker is never blocked writing to its stdout.
    for (;; ) {
      uint32_t seq = wake_seq_.load();
      if (stopping_.load() || frames_.push(frame)) {
        break;
      }
      wake_seq_.wait(seq);
    }
    bump();
  }
  worker_done_.store(true);
  bump();
}

std::optional<WorkerEngine::Frame> WorkerEngine::next_frame(
  const std::optional<Clock::time_point> & deadline)
{
  // Read the sequence first, so a frame pushed after the pop below changes it
  uint32_t seq = wake_seq_.load();
  Frame frame;
  if (frames_.pop(frame)) {
    bump();  // There is room in the queue for the reader thread
    return frame;
  }
  if (worker_done_.load()) {
    return std::nullopt;
  }
  if (deadline) {
    // std::atomic::wait has no timeout, so poll until the deadline
    auto now = Clock::now();
    if (now < *deadline) {
      std::this_thread::sleep_for(std::min<Clock::duration>(*deadline - now,
        std::chrono::milliseconds(5)));
    }
    return std::nullopt;
  }
  wake_seq_.wait(seq);
  return std::nullopt;
}

std::optional<std::string> WorkerEngine::start_worker()
{
  stop_worker();
  worker_done_.store(false);
  stopping_.store(false);

  auto process = std::make_unique<Subprocess>();
  if (auto error = process->start(argv_)) {
    return "cannot start worker: " + *error;
  }
  process_ = std::move(process);
  reader_ = std::make_unique<std::thread>(&WorkerEngine::read_frames, this);

  auto timeout = start_timeout_.value_or(DEFAULT_START_TIMEOUT);
  auto deadline = Clock::now() + timeout;
  RCLCPP_INFO(logger_, "Started worker %s; waiting for it to be ready", name_.c_str());
  for (;; ) {
    if (auto frame = next_frame(deadline)) {
      if (frame->type != 'H') {
        continue;  // Nothing else is expected before the hello
      }
      auto hello = parse_json(frame->payload);
      std::optional<std::string> error;
      auto protocol = hello.is_object() && hello.contains("protocol") &&
        hello["protocol"].is_number_integer() ? hello["protocol"].get<int>() : 0;
      if (!hello.is_object()) {
        error = "worker sent an invalid hello";
      } else if (auto it = hello.find("error"); it != hello.end() && !it->is_null()) {
        error = it->is_string() ? it->get<std::string>() : it->dump();
      } else if (protocol != PROTOCOL_VERSION) {
        error = audio2_stream::format("worker uses protocol {}, not {}", protocol,
            PROTOCOL_VERSION);
      }
      if (error) {
        stop_worker();
        return error;
      }
      voices_.clear();
      if (auto it = hello.find("voices"); it != hello.end() && it->is_array()) {
        for (const auto & voice : *it) {
          if (voice.is_string()) {
            voices_.push_back(voice.get<std::string>());
          }
        }
      }
      return std::nullopt;
    }
    if (worker_done_.load() && frames_.read_available() == 0) {
      int code = process_->wait();
      stop_worker();
      return audio2_stream::format("worker exited (code {}) before it was ready", code);
    }
    if (Clock::now() >= deadline) {
      stop_worker(false);
      return audio2_stream::format("worker was not ready within {} s",
               std::chrono::duration_cast<std::chrono::seconds>(timeout).count());
    }
  }
}

void WorkerEngine::stop_worker(bool responding)
{
  if (!process_) {
    return;
  }
  if (!worker_done_.load()) {
    send("{\"op\":\"shutdown\"}\n");
  }
  process_->close_stdin();
  if (!process_->wait_for(responding ? STOP_TIMEOUT : std::chrono::milliseconds(0))) {
    if (responding) {
      RCLCPP_WARN(logger_, "Worker %s did not exit when asked; terminating it", name_.c_str());
    }
    process_->terminate();
    if (!process_->wait_for(std::chrono::seconds(1))) {
      process_->kill();
      process_->wait();
    }
  }
  // The reader thread reads until the worker's stdout closes, discarding frames from now on
  stopping_.store(true);
  bump();
  if (reader_) {
    reader_->join();
    reader_.reset();
  }
  process_.reset();
  Frame frame;
  while (frames_.pop(frame)) {
  }
}

std::optional<std::string> WorkerEngine::synthesize(
  const TtsParams & params,
  const FormatCallback & on_format,
  const AudioCallback & on_audio,
  const std::atomic<bool> & stop)
{
  if (!process_ || worker_done_.load()) {
    if (process_) {
      RCLCPP_WARN(logger_, "Worker %s has exited; starting it again", name_.c_str());
    }
    if (auto error = start_worker()) {
      return error;
    }
  }

  uint32_t id = ++next_id_;
  nlohmann::json request = {
    {"op", "synthesize"}, {"id", id}, {"text", params.text}, {"voice", params.voice},
    {"model", params.model}, {"format", params.format}};
  if (!send(request.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) + "\n")) {
    stop_worker();
    return std::string("cannot send the request to the worker");
  }

  std::optional<TtsAudioFormat> format;
  std::size_t frame_bytes = 0;
  // Set when the request is cancelled because of an error found here
  std::optional<std::string> error;
  std::optional<Clock::time_point> cancel_deadline;
  auto cancel = [&]() {
      if (!cancel_deadline) {
        send(audio2_stream::format("{{\"op\":\"cancel\",\"id\":{}}}\n", id));
        cancel_deadline = Clock::now() + STOP_TIMEOUT;
      }
    };
  auto fail = [&](std::string message) {
      if (!error) {
        error = std::move(message);
      }
      cancel();
    };

  for (;; ) {
    if (stop.load()) {
      cancel();
    }
    auto frame = next_frame(cancel_deadline);
    if (!frame) {
      if (worker_done_.load() && frames_.read_available() == 0) {
        int code = process_->wait();
        stop_worker();
        return error ? error : audio2_stream::format("worker exited (code {}) during the request",
            code);
      }
      if (cancel_deadline && Clock::now() >= *cancel_deadline) {
        RCLCPP_WARN(logger_, "Worker %s did not end a cancelled request; restarting it",
          name_.c_str());
        stop_worker(false);
        return error ? error : std::string("worker did not end a cancelled request");
      }
      continue;
    }

    // A field of the wrong type in a frame's JSON throws; it is the worker's error
    try {
      if (frame->type == 'A') {
        if (frame->payload.size() < 4 || read_le32(frame->payload.data()) != id ||
          cancel_deadline)
        {
          continue;  // Another request's, or no longer wanted
        }
        if (!format) {
          fail("worker sent audio before its format");
          continue;
        }
        std::size_t bytes = frame->payload.size() - 4;
        if (bytes % frame_bytes != 0) {
          fail("worker sent audio that is not a whole number of frames");
          continue;
        }
        if (!on_audio(frame->payload.data() + 4, bytes / frame_bytes)) {
          cancel();
        }
        continue;
      }

      if (frame->type != 'F' && frame->type != 'E') {
        continue;  // A hello, or a frame type from a later protocol version
      }
      auto json = parse_json(frame->payload);
      if (!json.is_object() || !json.contains("id")) {
        fail(audio2_stream::format("worker sent an invalid '{}' frame", frame->type));
        continue;
      }
      if (json.value("id", 0u) != id) {
        continue;
      }

      if (frame->type == 'E') {
        if (auto it = json.find("error"); !error && it != json.end() && !it->is_null()) {
          error = it->is_string() ? it->get<std::string>() : it->dump();
        }
        return error;
      }

      // Format
      if (cancel_deadline) {
        continue;
      }
      if (format) {
        fail("worker reported its format more than once");
        continue;
      }
      auto sample_format = sample_format_from_name(string_member(json, "sample_format"));
      if (!sample_format) {
        fail("worker reported an unknown sample format '" + string_member(json, "sample_format") +
          "'");
        continue;
      }
      format = TtsAudioFormat{json.value("samplerate", 0), json.value("channels", 0),
        *sample_format};
      if (format->channels < 1) {
        fail("worker reported an invalid channel count");
        continue;
      }
      frame_bytes = static_cast<std::size_t>(format->channels) * sample_bytes(*sample_format);
      if (!on_format(*format)) {
        cancel();
      }
    } catch (const nlohmann::json::exception & e) {
      fail(std::string("worker sent an invalid frame: ") + e.what());
    }
  }
}

}  // namespace audio2_stream
