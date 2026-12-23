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

"""Launch audio2_tts_node, sending the speech of TtsRequests through an audio transport."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_node(context):
    """Start audio2_tts_node with the launch arguments as its parameters."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)
    provider = argument('provider')
    parameters = {
        'tts_topic': argument('tts_topic'),
        'tts_default_provider': provider,
        'audio_transport': argument('audio_transport'),
        'chunk_encoding': argument('chunk_encoding'),
        'frame_id': argument('frame_id'),
        'log_frames': argument('log_frames').lower() == 'true',
    }
    # Initialize the default provider at startup, so the first request is not delayed by it.
    # Set only when there is one: an empty list has no parameter type.
    if provider and argument('preload').lower() == 'true':
        parameters['tts_preload'] = [provider]
    return [Node(
        package='audio2_stream',
        executable='audio2_tts_node',
        name='audio2_tts_node',
        parameters=[parameters],
        output='screen',
        emulate_tty=True,
    )]


def generate_launch_description():
    """Start audio2_tts_node, with its main parameters available as launch arguments."""
    arguments = [
        DeclareLaunchArgument(
            'tts_topic',
            default_value='play_audio_chunks',
            description='Topic (or transport endpoint) the speech is sent to; '
                        'play_audio_chunks is where audio2_play_node plays from'),
        DeclareLaunchArgument(
            'provider',
            default_value='flite',
            description='Text-to-speech provider for requests that name none: a worker (piper, '
                        'espeak, voca), a plugin (flite, tone), or an HTTP template'),
        DeclareLaunchArgument(
            'preload',
            default_value='true',
            description='Initialize the provider at startup rather than for the first request'),
        DeclareLaunchArgument(
            'audio_transport',
            default_value='ros',
            description='How the chunks are sent: ros, or an installed transport plugin such as '
                        'websocket'),
        DeclareLaunchArgument(
            'chunk_encoding',
            default_value='s16le',
            description='Encoding of the chunks: s16le, f32le, wav or flac'),
        DeclareLaunchArgument(
            'frame_id',
            default_value='',
            description='header.frame_id of the chunks, such as the frame of the speaker; empty '
                        'for none'),
        DeclareLaunchArgument(
            'log_frames',
            default_value='false',
            description='Log every audio chunk'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=make_node)])
