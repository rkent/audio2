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
