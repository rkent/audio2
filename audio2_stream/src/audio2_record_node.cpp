#include <csignal>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nodes/audio2_record_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Audio2RecordNode>();
  rclcpp::spin(node);
  RCLCPP_INFO(Audio2RecordNode::rcl_logger, "audio2_record_node shutting down...");
  // As in the other nodes: release the node (closing its files) while rclcpp's handler still
  // absorbs a second SIGINT, then ignore SIGINT for the remaining teardown.
  node.reset();
  rclcpp::shutdown();
  std::signal(SIGINT, SIG_IGN);
  return 0;
}
