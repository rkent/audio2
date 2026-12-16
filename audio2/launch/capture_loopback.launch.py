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
Demo: capture audio from a microphone and play it, streamed over a ROS topic.

Captured audio normally goes to capture_audio_chunks; here audio2_capture_node publishes it
on play_audio_chunks instead, which audio2_play_node plays. Use headphones: a microphone near
the speakers will feed back. Run the nodes on different machines (same ROS_DOMAIN_ID) to hear
one computer's microphone on another.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start audio2_capture_node and audio2_play_node, connected by play_audio_chunks."""
    arguments = [
        DeclareLaunchArgument(
            'capture_device',
            default_value='default',
            description='Capture device ("default" for the system default)'),
        DeclareLaunchArgument(
            'channels',
            default_value='1',
            description='Number of channels to capture'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    launch_dir = PathJoinSubstitution([FindPackageShare('audio2_stream'), 'launch'])
    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([launch_dir, 'play.launch.py'])),
        launch_arguments={'device_name': LaunchConfiguration('device_name')}.items())
    capture_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([launch_dir, 'capture.launch.py'])),
        launch_arguments={
            'device_name': LaunchConfiguration('capture_device'),
            'channels': LaunchConfiguration('channels'),
            'audio_topic': 'play_audio_chunks',
        }.items())

    return LaunchDescription(arguments + [
        LogInfo(msg='Playing the microphone through the speakers: use headphones to avoid '
                    'feedback. Press Ctrl-C to stop.'),
        play_node,
        capture_node,
    ])
