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

"""Launch audio2_stt_node, transcribing audio streamed on a topic with a speech-to-text engine."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_node(context):
    """Start audio2_stt_node with the launch arguments as its parameters."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)
    parameters = {
        'audio_topic': argument('audio_topic'),
        'stt_default_provider': argument('provider'),
        'stt_model': argument('model'),
        'stt_language': argument('language'),
        'stt_prompt': argument('prompt'),
        'stt_preload': argument('preload').lower() == 'true',
        'log_frames': argument('log_frames').lower() == 'true',
    }
    # Partial results are a parameter of each engine that gives them; set for the engine used
    partial_interval = argument('partial_interval')
    if partial_interval:
        provider = argument('provider')
        if provider == 'level':
            raise ValueError('partial_interval is not for the level provider')
        parameters[f'{provider}.partial_interval_s'] = float(partial_interval)
    return [Node(
        package='audio2_stream',
        executable='audio2_stt_node',
        name='audio2_stt_node',
        parameters=[parameters],
        output='screen',
        emulate_tty=True,
    )]


def generate_launch_description():
    """Start audio2_stt_node, with its main parameters available as launch arguments."""
    arguments = [
        DeclareLaunchArgument(
            'audio_topic',
            default_value='captured_audio_chunks',
            description='Topic of AudioChunk messages to transcribe'),
        DeclareLaunchArgument(
            'provider',
            default_value='whisper',
            description='Speech-to-text provider (engine); level reports bursts of sound, for '
                        'testing'),
        DeclareLaunchArgument(
            'model',
            default_value='',
            description='Model for the engine, empty for its default (whisper: base.en; sherpa: '
                        'moonshine-tiny-en)'),
        DeclareLaunchArgument(
            'language',
            default_value='',
            description='Language of the speech, such as en; empty for the engine default'),
        DeclareLaunchArgument(
            'prompt',
            default_value='',
            description='Text to prime recognition with, such as names that may come up; can be '
                        'changed later with ros2 param set'),
        DeclareLaunchArgument(
            'partial_interval',
            default_value='',
            description='Seconds between partial results of speech still going on, for any '
                        'provider but level; empty for the engine default (none)'),
        DeclareLaunchArgument(
            'preload',
            default_value='true',
            description='Load the engine at startup rather than for the first stream'),
        DeclareLaunchArgument(
            'log_frames',
            default_value='false',
            description='Log every audio chunk'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=make_node)])
