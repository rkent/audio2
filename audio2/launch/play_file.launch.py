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

"""Demo: play a sound file through audio2_play_node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start audio2_play_node, then ask it to play a file once it is subscribed."""
    file = LaunchConfiguration('file')
    handle = LaunchConfiguration('handle')
    play_type = LaunchConfiguration('play_type')
    device_name = LaunchConfiguration('device_name')

    arguments = [
        DeclareLaunchArgument(
            'file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('audio2_samples'), 'kenney', 'congratulations.ogg']),
            description='Sound file to play: any format libsndfile reads'),
        DeclareLaunchArgument(
            'handle',
            default_value='0',
            description='StreamHeader.HANDLE_* value (0 mix, 1 mute, 2 queue, 3 cancel, '
                        '4 ignore)'),
        DeclareLaunchArgument(
            'play_type',
            default_value='0',
            description='PlayFile.PLAY_* value (0 once, 1 loop until stopped, 2 stop)'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'audio2_play.launch.py'])),
        launch_arguments={'device_name': device_name}.items())

    # `-w 1` waits for audio2_play_node to subscribe before publishing
    play_request = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
             '/play_file_local', 'audio2_stream_msgs/msg/PlayFile',
             ["{path: '", file, "', handle: ", handle, ', play_type: ', play_type, '}']],
        output='log')

    return LaunchDescription(arguments + [play_node, play_request])
