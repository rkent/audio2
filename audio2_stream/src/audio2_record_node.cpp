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

#include <csignal>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nodes/audio2_record_node.hpp"
#include "nodes/shutdown_service.hpp"
#include "nodes/node_main.hpp"

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Audio2RecordNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  // Ctrl-C, or a call to ~/shutdown, ends the spin
  auto shutdown_service = add_shutdown_service(*node, executor);
  executor.spin();
  RCLCPP_INFO(Audio2RecordNode::rcl_logger, "audio2_record_node shutting down...");
  // As in the other nodes: release the node (closing its files) while rclcpp's handler still
  // absorbs a second SIGINT, then ignore SIGINT for the remaining teardown.
  shutdown_service.reset();
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  std::signal(SIGINT, SIG_IGN);
  return 0;
}

int main(int argc, char ** argv)
{
  return run_node_main("audio2_record_node", run, argc, argv);
}
