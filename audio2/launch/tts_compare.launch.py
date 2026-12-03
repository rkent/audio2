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

"""Demo: the same sentence spoken by each text-to-speech provider in turn."""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def tts_requests(context):
    """Send one queued TtsRequest per provider, a little apart so they keep their order."""
    providers = [name.strip() for name in
                 LaunchConfiguration('providers').perform(context).split(',') if name.strip()]
    text = LaunchConfiguration('text').perform(context)
    actions = []
    for index, provider in enumerate(providers):
        # handle 2 (HANDLE_QUEUE): each waits for the ones before it. A provider that is not
        # installed is rejected by audio2_play_node with an error, and the others still play.
        message = (f"{{text: 'This is {provider}. {text}', provider: {{name: '{provider}'}}, "
                   'handle: 2}')
        actions.append(TimerAction(period=0.5 * index, actions=[
            LogInfo(msg=f'Requesting speech from provider {provider}'),
            ExecuteProcess(
                cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                     '/tts_request', 'audio2_stream_msgs/msg/TtsRequest', message],
                output='log'),
        ]))
    return actions


def generate_launch_description():
    """Start audio2_play_node, then queue a TtsRequest for each provider."""
    arguments = [
        DeclareLaunchArgument(
            'providers',
            default_value='espeak,piper,kitten-tts,tiny-tts,tone',
            description='Comma-separated text-to-speech providers, spoken in this order'),
        DeclareLaunchArgument(
            'text',
            default_value='The quick brown fox jumps over the lazy dog.',
            description='Text each provider speaks (no single quotes)'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'audio2_play.launch.py'])),
        launch_arguments={'device_name': LaunchConfiguration('device_name')}.items())

    return LaunchDescription(arguments + [play_node, OpaqueFunction(function=tts_requests)])
