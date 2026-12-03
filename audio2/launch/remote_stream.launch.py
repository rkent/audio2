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
Demo: stream a sound file over a ROS topic, for audio2_play_node to play.

audio2_play_remote_node reads the file and publishes it as AudioChunk messages on
audio_stream_chunks, which audio2_play_node subscribes to. Here both run on one machine; run
them on different machines (same ROS_DOMAIN_ID) to play a file on another computer's speakers.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start audio2_play_node and audio2_play_remote_node, then stream a file between them."""
    file = LaunchConfiguration('file')
    device_name = LaunchConfiguration('device_name')

    arguments = [
        DeclareLaunchArgument(
            'file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('audio2_samples'), 'kenney', 'spaceEngineLow_002.ogg']),
            description='Sound file to stream: any format libsndfile reads'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    launch_dir = PathJoinSubstitution([FindPackageShare('audio2_stream'), 'launch'])
    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([launch_dir, 'audio2_play.launch.py'])),
        launch_arguments={'device_name': device_name}.items())
    play_remote_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([launch_dir, 'audio2_play_remote.launch.py'])))

    # The PlayFile topic field names the topic the chunks are published on. `-w 1` waits for
    # audio2_play_remote_node to subscribe before publishing.
    stream_request = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
             '/play_file_remote', 'audio2_stream_msgs/msg/PlayFile',
             ["{path: '", file, "', topic: '/audio_stream_chunks'}"]],
        output='log')

    return LaunchDescription(arguments + [play_node, play_remote_node, stream_request])
