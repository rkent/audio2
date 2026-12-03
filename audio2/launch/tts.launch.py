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

"""Demo: speak text through audio2_play_node, with any text-to-speech provider."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start audio2_play_node, then send it one TtsRequest."""
    text = LaunchConfiguration('text')
    provider = LaunchConfiguration('provider')
    voice = LaunchConfiguration('voice')
    device_name = LaunchConfiguration('device_name')

    arguments = [
        DeclareLaunchArgument(
            'text',
            default_value='Hello from audio two. This is text to speech in ROS.',
            description='Text to speak (no single quotes)'),
        DeclareLaunchArgument(
            'provider',
            default_value='',
            description='Text-to-speech provider: a worker (piper, espeak, kitten-tts, '
                        'tiny-tts), the tone plugin, or an HTTP template (piper-http, ...). '
                        'Empty for the default provider, piper'),
        DeclareLaunchArgument(
            'voice',
            default_value='',
            description="Voice, in the provider's own terms; empty for its default"),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'audio2_play.launch.py'])),
        launch_arguments={'device_name': device_name}.items())

    # `-w 1` waits for audio2_play_node to subscribe before publishing. A worker provider is
    # started on its first request, so the first speech can take a few seconds.
    tts_request = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
             '/tts_request', 'audio2_stream_msgs/msg/TtsRequest',
             ["{text: '", text, "', provider: {name: '", provider, "', voice: '", voice,
              "'}}"]],
        output='log')

    return LaunchDescription(arguments + [play_node, tts_request])
