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
Demo: report, and optionally set, the gain of an ALSA mixer control (Linux), then exit.

alsa_gain_node publishes the control's gain and mute state on alsa_gain. If the percent
argument is given, the gain is first set to it. One report of the gain is then printed, and
the launch exits.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler,
                            Shutdown, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def report_gain():
    """Print the next gain report from alsa_gain_node, then shut the launch down."""
    echo = ExecuteProcess(
        # With the message type, echo waits for the topic instead of failing when it hasn't
        # discovered it yet
        cmd=['ros2', 'topic', 'echo', '--once', '/alsa_gain', 'alsa_gain_msgs/msg/AlsaGain'],
        output='screen')
    exit_after = RegisterEventHandler(OnProcessExit(
        target_action=echo,
        on_exit=[Shutdown(reason='gain reported')]))
    return [exit_after, echo]


def generate_launch_description():
    """Start alsa_gain_node; optionally set the gain; report the gain, then exit."""
    control = LaunchConfiguration('control')
    device = LaunchConfiguration('device')
    percent = LaunchConfiguration('percent')
    muted = LaunchConfiguration('muted')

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
                        'empty to only report the gain'),
        DeclareLaunchArgument(
            'muted',
            default_value='false',
            description='Whether to mute the control, when percent is given'),
        DeclareLaunchArgument(
            'publish_period',
            default_value='2.0',
            description='Seconds between publications of the gain'),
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

    set_gain = PythonExpression(["'", percent, "' != ''"])
    set_request = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
             '/alsa_gain_set', 'alsa_gain_msgs/msg/AlsaGain',
             ["{control: '", control, "', device: '", device, "', percent: [", percent,
              '], muted: ', muted, '}']],
        output='log')
    # alsa_gain_node ignores requests for any other control or device, and requests that
    # arrive before its mixer is ready, so wait a little before sending one. The report
    # starts once the request is sent, so it shows the new gain.
    set_then_report = [
        TimerAction(period=2.0, condition=IfCondition(set_gain), actions=[set_request]),
        RegisterEventHandler(OnProcessExit(target_action=set_request,
                                           on_exit=report_gain())),
    ]
    report_only = TimerAction(period=2.0, condition=UnlessCondition(set_gain),
                              actions=report_gain())

    # alsa_gain_node exits if it cannot open the control; there is then no report to wait for
    node_exit = RegisterEventHandler(OnProcessExit(
        target_action=gain_node,
        on_exit=[Shutdown(reason='alsa_gain_node exited')]))

    return LaunchDescription(
        arguments + [gain_node, node_exit] + set_then_report + [report_only])
