# Copyright (c) 2026 R. Kent James <kent@caspia.com>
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

"""
Demo: report, and optionally set, an ALSA mixer control's gain and mute state (Linux), then exit.

alsa_gain_node publishes the control's gain on alsa_gain and its mute state on alsa_mute. If the
percent or muted argument is given, that is first set. One report of each is then printed, and
the launch exits.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def request(topic, message_type, value, context):
    """Send alsa_gain_node a request with the value, for the launch's control and device."""
    control = LaunchConfiguration('control').perform(context)
    device = LaunchConfiguration('device').perform(context)
    return ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1', topic, message_type,
             f"{{control: '{control}', device: '{device}', {value}}}"],
        output='log')


def report(topic, message_type):
    """Print the next message on a topic of alsa_gain_node."""
    # With the message type, echo waits for the topic instead of failing when it hasn't
    # discovered it yet
    return ExecuteProcess(
        cmd=['ros2', 'topic', 'echo', '--once', topic, message_type], output='screen')


def set_then_report(context):
    """Set the gain and mute state that are given, report both, then shut the launch down."""
    gain_type = 'alsa_gain_msgs/msg/AlsaGain'
    mute_type = 'alsa_gain_msgs/msg/AlsaMute'
    percent = LaunchConfiguration('percent').perform(context)
    muted = LaunchConfiguration('muted').perform(context)
    steps = []
    if percent:
        steps.append(request('/alsa_gain_set', gain_type, f'percent: [{percent}]', context))
    if muted:
        steps.append(request('/alsa_mute_set', mute_type, f'muted: {muted}', context))
    steps += [report('/alsa_gain', gain_type), report('/alsa_mute', mute_type)]

    # Each step starts when the one before it exits, so the reports show what was set
    following = steps[1:] + [Shutdown(reason='gain and mute state reported')]
    handlers = [
        RegisterEventHandler(OnProcessExit(target_action=step, on_exit=[after]))
        for step, after in zip(steps, following)]
    # alsa_gain_node ignores requests that arrive before its mixer is ready, so wait a little
    return handlers + [TimerAction(period=2.0, actions=[steps[0]])]


def generate_launch_description():
    """Start alsa_gain_node, set what is given, report the gain and mute state, then exit."""
    control = LaunchConfiguration('control')
    device = LaunchConfiguration('device')

    arguments = [
        DeclareLaunchArgument(
            'control',
            default_value='auto',
            description='ALSA mixer control (list them with `amixer -D <device> scontrols`), '
                        'or auto to choose the main volume control, e.g. Master or Speaker'),
        DeclareLaunchArgument(
            'device',
            default_value='default',
            description='ALSA device that has the control'),
        DeclareLaunchArgument(
            'percent',
            default_value='',
            description='Gain to set, 0 to 100 percent of full scale, for all channels; '
                        'empty to leave the gain alone'),
        DeclareLaunchArgument(
            'muted',
            default_value='',
            description='true to mute the control, false to unmute it; '
                        'empty to leave the mute state alone'),
        DeclareLaunchArgument(
            'publish_period',
            default_value='2.0',
            description='Seconds between publications of the gain and mute state'),
    ]

    gain_node = Node(
        package='alsa_gain',
        executable='alsa_gain',
        parameters=[{
            'control': ParameterValue(control, value_type=str),
            'device': ParameterValue(device, value_type=str),
            'publish_period': ParameterValue(LaunchConfiguration('publish_period'),
                                             value_type=float),
        }],
        output='screen',
        emulate_tty=True,
    )

    # alsa_gain_node exits if it cannot open the control; there is then no report to wait for
    node_exit = RegisterEventHandler(OnProcessExit(
        target_action=gain_node,
        on_exit=[Shutdown(reason='alsa_gain_node exited')]))

    return LaunchDescription(
        arguments + [gain_node, node_exit, OpaqueFunction(function=set_then_report)])
