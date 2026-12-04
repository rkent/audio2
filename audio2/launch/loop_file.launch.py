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

"""Demo: play a sound file in a loop through audio2_play_node, then stop it."""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# PlayFile.PLAY_* values
PLAY_LOOP = 1
PLAY_STOP = 2


def play_file_request(file, play_type):
    """Return a process that sends one PlayFile request once audio2_play_node subscribes."""
    # `-w 1` waits for audio2_play_node to subscribe before publishing
    return ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
             '/play_file_local', 'audio2_stream_msgs/msg/PlayFile',
             ["{path: '", file, f"', play_type: {play_type}}}"]],
        output='log')


def generate_launch_description():
    """Start audio2_play_node, request a looping file, and stop it after a while."""
    file = LaunchConfiguration('file')
    duration = LaunchConfiguration('duration')

    arguments = [
        DeclareLaunchArgument(
            'file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('audio2_samples'), 'kenney', 'spaceEngineLow_002.ogg']),
            description='Sound file to loop: any format libsndfile reads'),
        DeclareLaunchArgument(
            'duration',
            default_value='10.0',
            description='Seconds to loop the file before stopping it'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'audio2_play.launch.py'])),
        launch_arguments={'device_name': LaunchConfiguration('device_name')}.items())

    loop_request = play_file_request(file, PLAY_LOOP)

    # Time the loop from when its request was sent, not from launch: starting
    # `ros2 topic pub` and waiting for the subscriber takes a second or two.
    stop_after_duration = RegisterEventHandler(OnProcessExit(
        target_action=loop_request,
        on_exit=[
            LogInfo(msg=['Looping ', file, ' for ', duration, ' seconds']),
            TimerAction(period=duration, actions=[
                LogInfo(msg='Stopping the loop. Done: press Ctrl-C to exit'),
                play_file_request(file, PLAY_STOP),
            ]),
        ]))

    return LaunchDescription(arguments + [play_node, loop_request, stop_after_duration])
