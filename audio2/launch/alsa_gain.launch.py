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
Demo: watch and set the gain of an ALSA mixer control (Linux).

alsa_gain_node publishes the control's gain and mute state on alsa_gain. If the percent
argument is given, the gain is set to it once the node is running, and a sound is played so
you can hear the result.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start alsa_gain_node and audio2_play_node; optionally set the gain and play a sound."""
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
                        'empty to only watch the gain'),
        DeclareLaunchArgument(
            'muted',
            default_value='false',
            description='Whether to mute the control, when percent is given'),
        DeclareLaunchArgument(
            'publish_rate',
            default_value='2.0',
            description='Seconds between publications of the gain'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device for the test sound ("default" for the system '
                        'default)'),
    ]

    gain_node = Node(
        package='alsa_gain',
        executable='alsa_gain',
        parameters=[{
            'control': ParameterValue(control, value_type=str),
            'device': ParameterValue(device, value_type=str),
            'publish_rate': ParameterValue(LaunchConfiguration('publish_rate'), value_type=float),
        }],
        output='screen',
        emulate_tty=True,
    )

    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'audio2_play.launch.py'])),
        launch_arguments={'device_name': LaunchConfiguration('device_name')}.items())

    set_gain = IfCondition(PythonExpression(["'", percent, "' != ''"]))
    sound = PathJoinSubstitution([FindPackageShare('audio2_samples'), 'kenney',
                                  'congratulations.ogg'])
    # alsa_gain_node ignores requests for any other control or device, and requests that
    # arrive before its mixer is ready, so wait a little before sending one
    set_and_play = TimerAction(period=2.0, condition=set_gain, actions=[
        ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                 '/alsa_gain_set', 'alsa_gain_msgs/msg/AlsaGain',
                 ["{control: '", control, "', device: '", device, "', percent: [", percent,
                  '], muted: ', muted, '}']],
            output='log'),
        TimerAction(period=2.0, actions=[
            ExecuteProcess(
                cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                     '/play_file_local', 'audio2_stream_msgs/msg/PlayFile',
                     ["{path: '", sound, "'}"]],
                output='log'),
        ]),
    ])

    return LaunchDescription(arguments + [gain_node, play_node, set_and_play])
