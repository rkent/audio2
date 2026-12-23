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
Demo: speak text on one node, and play the speech on another.

audio2_tts_node speaks the request with a text-to-speech engine and publishes the speech as
AudioChunk messages on play_audio_chunks, which audio2_play_node subscribes to. Here both run
on one machine; run them on different machines (same ROS_DOMAIN_ID) to synthesize speech on one
computer and play it on another's speakers, or run several play nodes to speak on all of them.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start audio2_play_node and audio2_tts_node, then send one TtsRequest to the tts node."""
    text = LaunchConfiguration('text')
    provider = LaunchConfiguration('provider')
    voice = LaunchConfiguration('voice')
    device_name = LaunchConfiguration('device_name')

    arguments = [
        DeclareLaunchArgument(
            'text',
            default_value='This speech was made by one node, and played by another.',
            description='Text to speak (no single quotes)'),
        DeclareLaunchArgument(
            'provider',
            default_value='flite',
            description='Text-to-speech provider: a worker (piper, espeak, voca), '
                        'a plugin (flite, tone), or an HTTP template (piper-http, ...)'),
        DeclareLaunchArgument(
            'voice',
            default_value='',
            description="Voice, in the provider's own terms; empty for its default"),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    launch_dir = PathJoinSubstitution([FindPackageShare('audio2_stream'), 'launch'])
    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([launch_dir, 'play.launch.py'])),
        launch_arguments={'device_name': device_name}.items())
    # Its default tts_topic, play_audio_chunks, is the topic audio2_play_node plays from. The
    # provider is initialized at startup.
    tts_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([launch_dir, 'tts.launch.py'])),
        launch_arguments={'provider': provider}.items())

    # audio2_tts_node listens on tts_request_remote, not tts_request, which audio2_play_node
    # would speak itself. `-w 1` waits for audio2_tts_node to subscribe before publishing.
    tts_request = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
             '/tts_request_remote', 'audio2_stream_msgs/msg/TtsRequest',
             ["{text: '", text, "', provider: {name: '", provider, "', voice: '", voice,
              "'}}"]],
        output='log')

    return LaunchDescription(arguments + [play_node, tts_node, tts_request])
