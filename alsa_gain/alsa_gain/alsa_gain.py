# Copyright 2026 R. Kent James <kent@caspia.com>
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

import logging
import threading

from alsa_gain_msgs.msg import AlsaGain

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .mixer_thread import is_auto, MixerThread, volume_to_set


class MixerFailed(Exception):
    """The mixer control could not be opened; the reason has been logged."""


class AlsaGainNode(Node):

    def __init__(self):
        super().__init__('alsa_gain_node')

        self.publisher = self.create_publisher(AlsaGain, 'alsa_gain', 10)
        self.subscriber = self.create_subscription(
            AlsaGain,
            'alsa_gain_set',
            self.handle_set_gain,
            10
        )

        # Declare and read ROS2 parameters for mixer control and device. control 'auto' (or
        # empty) chooses the device's main volume control, e.g. Master or Speaker.
        self.declare_parameter('control', 'auto')
        self.declare_parameter('device', 'default')
        self.declare_parameter('publish_period', 5.0)  # seconds between publications
        self.control = self.get_parameter('control').value
        self.device = self.get_parameter('device').value
        publish_period = self.get_parameter('publish_period').value
        if publish_period <= 0.0:
            message = f'publish_period must be positive, not {publish_period}'
            self.get_logger().error(message)
            raise ValueError(message)

        self.get_logger().info(
            f'Using mixer control={self.control}, device={self.device}'
        )

        # guard condition used to trigger publish on changes
        self.publish_guard = self.create_guard_condition(self.publish_gain)
        # Initialize the ALSA Mixer object
        self.mixer_thread = MixerThread(
            self.control, self.device, self.publish_guard, log=self.get_logger())
        self.thread = threading.Thread(target=self.mixer_thread.run)
        self.thread.start()

        # Publish the gain every publish_period seconds, as well as when it changes
        self.timer = self.create_timer(publish_period, self.publish_gain)

    def handle_set_gain(self, msg: AlsaGain):
        if not self.mixer_thread.ready:
            self.get_logger().warning('Mixer not ready yet, cannot set gain.')
            return
        if msg.device != self.device or not self.is_our_control(msg.control):
            return
        percent = list(msg.percent)
        muted = msg.muted
        self.get_logger().info(
            f'Received Set Gain Request: percent: {percent}, muted: {muted}'
        )
        # Only set changes to prevent excessive ALSA calls and ROS messages
        try:
            volume = volume_to_set(self.mixer_thread.volume, percent)
        except ValueError as e:
            self.get_logger().warning(f'Ignoring the request: {e}')
            return
        if volume is not None:
            self.mixer_thread.volume = volume
        s_muted = self.mixer_thread.muted
        if s_muted != muted:
            self.get_logger().debug(f'Setting muted to {muted}, from {s_muted}')
            self.mixer_thread.muted = muted

    def is_our_control(self, control: str) -> bool:
        """
        Tell whether a request's control name means this node's control.

        That is the control's name, or the name the node was given: so with control 'auto',
        a request may name 'auto' (or leave it empty), or the control chosen.
        """
        if control in (self.control, self.mixer_thread.control):
            return True
        return is_auto(self.control) and is_auto(control)

    def publish_gain(self):
        if self.mixer_thread.failed:
            raise MixerFailed()
        if not self.mixer_thread.ready:
            self.get_logger().debug('Mixer not ready yet, skipping publish.')
            return
        msg = AlsaGain()
        msg.control = self.mixer_thread.control
        msg.device = self.device
        msg.percent = self.mixer_thread.volume
        msg.muted = self.mixer_thread.muted
        self.publisher.publish(msg)
        self.get_logger().debug(f'Published gain: {list(msg.percent)}%, muted: {msg.muted}')


def main(args=None):
    """Run alsa_gain_node. Return 1 if its parameters are invalid or the mixer cannot open."""
    # rclpy.init() is a context manager only from Kilted on, so shut down explicitly
    rclpy.init(args=args)
    node = None
    result = 0
    try:
        node = AlsaGainNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError:
        result = 1  # Invalid parameters, already logged
    except MixerFailed:
        node.get_logger().error(
            f"Cannot use control '{node.control}' on device '{node.device}', exiting")
        result = 1
    finally:
        if node is not None:
            # After Ctrl-C the ROS context is already shut down, and the node's logger can no
            # longer publish to /rosout, so the thread logs its closing to Python's logging
            node.mixer_thread.log = logging.getLogger('alsa_gain_node')
            node.mixer_thread.close()
            node.thread.join()
            node.destroy_node()
        rclpy.try_shutdown()
    return result
