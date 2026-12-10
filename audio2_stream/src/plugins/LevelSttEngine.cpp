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

// A speech-to-text engine that reports each burst of sound, rather than the words in it. It is
// installed as provider "level", for testing the engine plugin mechanism and audio2_stt_node
// without a speech recognizer, and as an example of an engine plugin that finds speech itself.
//
// Each burst is reported as a final result whose text is "[sound 1.23 s]", its length. A burst
// starts when the level of 20 ms of audio exceeds the parameter level.threshold_db (dBFS, default
// -40), and ends after level.min_silence_ms (default 300) below it. Bursts shorter than
// level.min_sound_ms (default 100) are ignored.

#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>

#include "audio2_stream/SttEngine.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace audio2_stream
{

class LevelSttEngine : public SttEngine
{
public:
  static constexpr int SAMPLERATE = 16000;
  // Level is measured over windows of this many frames (20 ms)
  static constexpr std::size_t WINDOW_FRAMES = SAMPLERATE / 50;

  struct Settings
  {
    double threshold = 0.01;  // RMS, from threshold_db
    std::size_t min_silence_windows = 15;
    std::size_t min_sound_windows = 5;
  };

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override
  {
    auto declare = [&](const std::string & parameter, auto value, const char * description) {
        const std::string full = name + "." + parameter;
        if (!node.has_parameter(full)) {
          rcl_interfaces::msg::ParameterDescriptor desc;
          desc.description = description;
          desc.read_only = true;
          node.declare_parameter(full, value, desc);
        }
        return node.get_parameter(full);
      };
    const double threshold_db = declare("threshold_db", -40.0,
        "Level above which audio is sound, in dBFS").as_double();
    const int64_t min_silence_ms = declare("min_silence_ms", int64_t{300},
        "Silence that ends a burst of sound, in milliseconds").as_int();
    const int64_t min_sound_ms = declare("min_sound_ms", int64_t{100},
        "Shortest burst of sound reported, in milliseconds").as_int();
    if (min_silence_ms <= 0 || min_sound_ms < 0) {
      return std::string("min_silence_ms must be positive, and min_sound_ms not negative");
    }
    settings_.threshold = std::pow(10.0, threshold_db / 20.0);
    settings_.min_silence_windows = static_cast<std::size_t>((min_silence_ms + 19) / 20);
    settings_.min_sound_windows = static_cast<std::size_t>((min_sound_ms + 19) / 20);
    return std::nullopt;
  }

  SttInputFormat input_format() const override {return {SAMPLERATE, 1};}

  std::unique_ptr<SttSession> start(
    const SttParams &, const ResultCallback & on_result, const std::atomic<bool> &,
    std::string &) override
  {
    return std::make_unique<Session>(settings_, on_result);
  }

  // Sessions share no state
  bool thread_safe() const override {return true;}

private:
  class Session : public SttSession
  {
public:
    Session(Settings settings, ResultCallback on_result)
    : settings_(settings), on_result_(std::move(on_result)) {}

    std::optional<std::string> feed(const float * samples, std::size_t frames) override
    {
      for (std::size_t i = 0; i < frames; ++i) {
        sum_squares_ += static_cast<double>(samples[i]) * samples[i];
        if (++in_window_ == WINDOW_FRAMES) {
          end_window(std::sqrt(sum_squares_ / WINDOW_FRAMES) > settings_.threshold);
          sum_squares_ = 0.0;
          in_window_ = 0;
        }
      }
      return std::nullopt;
    }

    std::optional<std::string> finish() override
    {
      if (in_sound_) {
        report();
      }
      return std::nullopt;
    }

private:
    void end_window(bool loud)
    {
      ++window_;
      if (loud) {
        if (!in_sound_) {
          in_sound_ = true;
          sound_start_ = window_ - 1;
        }
        sound_end_ = window_;
      } else if (in_sound_ && window_ - sound_end_ >= settings_.min_silence_windows) {
        report();
      }
    }

    void report()
    {
      in_sound_ = false;
      if (sound_end_ - sound_start_ < settings_.min_sound_windows) {
        return;
      }
      SttTranscript transcript;
      transcript.start_seconds = static_cast<double>(sound_start_ * WINDOW_FRAMES) / SAMPLERATE;
      transcript.end_seconds = static_cast<double>(sound_end_ * WINDOW_FRAMES) / SAMPLERATE;
      char text[64];
      std::snprintf(text, sizeof(text), "[sound %.2f s]",
        transcript.end_seconds - transcript.start_seconds);
      transcript.text = text;
      on_result_(transcript);
    }

    Settings settings_;
    ResultCallback on_result_;
    double sum_squares_ = 0.0;
    std::size_t in_window_ = 0;
    // Windows completed, and the first and one past the last loud window of the current burst
    std::size_t window_ = 0;
    std::size_t sound_start_ = 0;
    std::size_t sound_end_ = 0;
    bool in_sound_ = false;
  };

  Settings settings_;
};

}  // namespace audio2_stream

PLUGINLIB_EXPORT_CLASS(audio2_stream::LevelSttEngine, audio2_stream::SttEngine)
