// The ~/shutdown service of the audio2 nodes: a std_srvs/srv/Empty call that stops the node's
// executor, so the process exits through the same cleanup as after Ctrl-C.
//
// A launch file that ends on its own (with the Shutdown action) stops its nodes with SIGINT, which
// Windows does not support, so launch kills them there instead, skipping their cleanup and
// reporting them as died. Calling this service first lets them exit cleanly on any platform.
#ifndef AUDIO2_STREAM__NODES__SHUTDOWN_SERVICE_HPP_
#define AUDIO2_STREAM__NODES__SHUTDOWN_SERVICE_HPP_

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

#endif  // AUDIO2_STREAM__NODES__SHUTDOWN_SERVICE_HPP_
