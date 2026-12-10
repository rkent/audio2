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

// The ~/shutdown service of the audio2 nodes: a std_srvs/srv/Empty call that stops the node's
// executor, so the process exits through the same cleanup as after Ctrl-C.
//
// A launch file that ends on its own (with the Shutdown action) stops its nodes with SIGINT, which
// Windows does not support, so launch kills them there instead, skipping their cleanup and
// reporting them as died. Calling this service first lets them exit cleanly on any platform.
#ifndef NODES__SHUTDOWN_SERVICE_HPP_
#define NODES__SHUTDOWN_SERVICE_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"

// Add node's ~/shutdown service, which cancels executor: its spin() then returns once the reply
// is sent. Keep the returned service until spin() returns.
inline rclcpp::Service<std_srvs::srv::Empty>::SharedPtr add_shutdown_service(
  rclcpp::Node & node, rclcpp::Executor & executor)
{
  auto logger = node.get_logger();
  return node.create_service<std_srvs::srv::Empty>(
    "~/shutdown",
    [logger, &executor](
      const std::shared_ptr<std_srvs::srv::Empty::Request>,
      std::shared_ptr<std_srvs::srv::Empty::Response>)
    {
      RCLCPP_INFO(logger, "Shutdown requested by service call");
      executor.cancel();
    });
}

#endif  // NODES__SHUTDOWN_SERVICE_HPP_
