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
Demo: speech-to-text of the microphone.

audio2_node captures the microphone, with the echo of whatever it plays cancelled, and
audio2_stt_node transcribes it, with whisper by default. What it hears is logged, and published
as SttResult messages on stt_result:

    ros2 topic echo /stt_result

An HTTP provider sends each utterance to a transcription server instead, such as OpenAI's:

    OPENAI_API_KEY=sk-... ros2 launch audio2 stt.launch.py provider:=openai

Without a microphone, stream a recording onto the topic instead (see the README).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(launch_file, arguments):
    """Include a launch file of audio2_stream, passing it the given launch arguments."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('audio2_stream'), 'launch', launch_file])),
        launch_arguments={name: LaunchConfiguration(name) for name in arguments}.items())


def generate_launch_description():
    """Start audio2_node and audio2_stt_node."""
    arguments = [
        DeclareLaunchArgument(
            'capture_device', default_value='default',
            description='Capture device: "default" for the system default'),
        DeclareLaunchArgument(
            'device_name', default_value='default',
            description='Playback device, whose sound is cancelled from the microphone'),
        DeclareLaunchArgument(
            'echo_cancel', default_value='true',
            description='Cancel the echo of the audio audio2_node plays'),
        DeclareLaunchArgument(
            'audio_topic', default_value='captured_audio_chunks',
            description='Topic the microphone is published, and transcribed, on'),
        DeclareLaunchArgument(
            'provider', default_value='whisper',
            description='Speech-to-text provider: whisper, sherpa, an HTTP provider (openai, '
                        'groq, whisper_server), or level, which reports bursts of sound, for '
                        'testing'),
        DeclareLaunchArgument(
            'model', default_value='',
            description='Model for the provider, empty for its default (whisper: base.en; '
                        'sherpa: moonshine-tiny-en; openai: gpt-4o-mini-transcribe)'),
        DeclareLaunchArgument(
            'language', default_value='',
            description='Language of the speech, such as en; empty for the provider default'),
        DeclareLaunchArgument(
            'partial_interval', default_value='',
            description='Seconds between partial results of speech still going on (any '
                        'provider but level); empty for none'),
    ]
    return LaunchDescription(arguments + [
        include('audio2.launch.py',
                ['capture_device', 'device_name', 'echo_cancel', 'audio_topic']),
        include('audio2_stt.launch.py',
                ['audio_topic', 'provider', 'model', 'language', 'partial_interval']),
    ])
