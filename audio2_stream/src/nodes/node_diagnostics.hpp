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

// Diagnostics of the audio2 nodes: each node publishes its status regularly on /diagnostics, as
// diagnostic_msgs/DiagnosticArray, where rqt_runtime_monitor, the diagnostic aggregator and
// Foxglove find it. Published directly, rather than with diagnostic_updater, which is not part
// of ros-base.
#ifndef NODES__NODE_DIAGNOSTICS_HPP_
#define NODES__NODE_DIAGNOSTICS_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

class NodeDiagnostics
{
public:
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  // Fills in the node's statuses: their level, message, hardware_id and values. Their names are
  // given the node's name in front ("audio2_play_node: playback").
  using Fill = std::function<void (std::vector<Status> & statuses)>;

  // Declares the node's read-only diagnostics_period parameter, and publishes the statuses fill
  // gives that often, in the node's default callback group. Keep it as long as the node.
  NodeDiagnostics(rclcpp::Node & node, Fill fill)
  : node_(node), fill_(std::move(fill))
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "How often to publish the node's status on /diagnostics, in seconds";
    descriptor.additional_constraints = "0 for never.";
    descriptor.read_only = true;
    const double period = node.declare_parameter<double>("diagnostics_period", 1.0, descriptor);
    if (period <= 0.0) {
      return;
    }
    publisher_ = node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    timer_ = node.create_wall_timer(std::chrono::duration<double>(period), [this]() {publish();});
  }

  // A status, with values added by add()
  static Status make(std::string name, uint8_t level, std::string message)
  {
    Status status;
    status.name = std::move(name);
    status.level = level;
    status.message = std::move(message);
    return status;
  }

  static void add(Status & status, std::string key, std::string value)
  {
    diagnostic_msgs::msg::KeyValue entry;
    entry.key = std::move(key);
    entry.value = std::move(value);
    status.values.push_back(std::move(entry));
  }

  // Raise status's level to level, if it is lower, and add why to its message
  static void raise(Status & status, uint8_t level, const std::string & why)
  {
    if (level > status.level) {
      status.level = level;
    }
    status.message += (status.message.empty() ? "" : "; ") + why;
  }

  // Publish now, as the timer does
  void publish()
  {
    if (!publisher_) {
      return;
    }
    std::vector<Status> statuses;
    fill_(statuses);
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = node_.now();
    for (auto & status : statuses) {
      status.name = std::string(node_.get_name()) + ": " + status.name;
      array.status.push_back(std::move(status));
    }
    publisher_->publish(array);
  }

private:
  rclcpp::Node & node_;
  Fill fill_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace audio2_stream

#endif  // NODES__NODE_DIAGNOSTICS_HPP_
