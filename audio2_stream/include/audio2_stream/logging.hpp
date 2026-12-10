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

#ifndef AUDIO2_STREAM__LOGGING_HPP_
#define AUDIO2_STREAM__LOGGING_HPP_

// Loggers of the audio2_stream library. Their names form a hierarchy under "audio2_stream", so
//   --ros-args --log-level audio2_stream:=debug
// shows the library's debug detail (device opens, stream threads starting and ending). Logging
// for every audio chunk, about 100 lines a second for each stream, goes to its own logger,
// audio2_stream.frames, at debug level. It is off unless a node's log_frames parameter is true,
// or it is asked for directly:
//   --ros-args --log-level audio2_stream.frames:=debug

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"
#include "rcutils/error_handling.h"
#include "rcutils/logging.h"

namespace audio2_stream::logging
{

inline constexpr const char * FRAMES_LOGGER = "audio2_stream.frames";
inline constexpr const char * LOG_FRAMES_PARAMETER = "log_frames";

// The handle of the callback that applies the log_frames parameter. Humble's rclcpp (16) has no
// callbacks run after parameters are set, so there it is one run before, which accepts them all.
#if RCLCPP_VERSION_MAJOR >= 17
using LogFramesCallbackHandle = rclcpp::node_interfaces::PostSetParametersCallbackHandle;
#else
using LogFramesCallbackHandle = rclcpp::node_interfaces::OnSetParametersCallbackHandle;
#endif

// Audio streams: their sources and sinks, and the formats they choose
inline const rclcpp::Logger & stream()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.stream");
  return logger;
}

// Per-chunk tracing of the audio path, at debug level only
inline const rclcpp::Logger & frames()
{
  static const rclcpp::Logger logger = rclcpp::get_logger(FRAMES_LOGGER);
  return logger;
}

// Audio device backends
inline const rclcpp::Logger & device()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.device");
  return logger;
}

// Sound file reading, writing and conversion
inline const rclcpp::Logger & file()
{
  static const rclcpp::Logger logger = rclcpp::get_logger("audio2_stream.file");
  return logger;
}

// Turns per-chunk logging on (debug level) or off.
inline void set_log_frames(bool enable)
{
  if (rcutils_logging_set_logger_level(FRAMES_LOGGER,
    enable ? RCUTILS_LOG_SEVERITY_DEBUG : RCUTILS_LOG_SEVERITY_INFO) != RCUTILS_RET_OK)
  {
    RCLCPP_WARN(stream(), "Cannot set the level of logger %s: %s", FRAMES_LOGGER,
      rcutils_get_error_string().str);
    rcutils_reset_error();
  }
}

// Declares the node's log_frames parameter and applies it, now and whenever it is set. While it
// is false, per-chunk logging stays off even with --log-level audio2_stream:=debug; a level given
// for audio2_stream.frames itself on the command line is kept. Hold the returned handle for as
// long as the node lives.
inline LogFramesCallbackHandle::SharedPtr
declare_log_frames_parameter(rclcpp::Node & node)
{
  auto desc = rcl_interfaces::msg::ParameterDescriptor();
  desc.description = "Log every audio chunk (debug output from the audio2_stream.frames logger)";
  desc.additional_constraints =
    "About 100 lines a second for each stream; for debugging only. Can be changed while running.";
  const bool enable = node.declare_parameter<bool>(LOG_FRAMES_PARAMETER, false, desc);
  if (enable || rcutils_logging_get_logger_level(FRAMES_LOGGER) == RCUTILS_LOG_SEVERITY_UNSET) {
    set_log_frames(enable);
  }
  auto apply = [](const std::vector<rclcpp::Parameter> & parameters) {
      for (const auto & parameter : parameters) {
        if (parameter.get_name() == LOG_FRAMES_PARAMETER) {
          set_log_frames(parameter.as_bool());
        }
      }
    };
#if RCLCPP_VERSION_MAJOR >= 17
  return node.add_post_set_parameters_callback(apply);
#else
  return node.add_on_set_parameters_callback(
    [apply](const std::vector<rclcpp::Parameter> & parameters) {
      apply(parameters);
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      return result;
    });
#endif
}

}  // namespace audio2_stream::logging

#endif  // AUDIO2_STREAM__LOGGING_HPP_
