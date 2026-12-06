// audio2_node: audio2_play_node and audio2_capture_node in one process, so that the capture
// node can cancel the echo of what the play node plays (see doc/Nodes/audio2_node.md).

#include <csignal>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nodes/audio2_capture_node.hpp"
#include "nodes/audio2_play_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  static const auto logger = rclcpp::get_logger("audio2_node");

  // The capture node makes the echo reference, at its samplerate; the play node adds what it
  // plays to it
  auto capture_node = std::make_shared<Audio2CaptureNode>(rclcpp::NodeOptions(), true);
  auto play_node = std::make_shared<Audio2PlayNode>(rclcpp::NodeOptions(),
      capture_node->echo_reference());

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(play_node);
  executor.add_node(capture_node);
  executor.spin();
  RCLCPP_INFO(logger, "audio2_node shutting down...");
  // As in the other nodes: release the nodes (closing streams and audio devices) while rclcpp's
  // handler still absorbs a second SIGINT, then ignore SIGINT for the remaining teardown.
  executor.remove_node(play_node);
  executor.remove_node(capture_node);
  play_node.reset();
  capture_node.reset();
  rclcpp::shutdown();
  std::signal(SIGINT, SIG_IGN);
  return 0;
}
