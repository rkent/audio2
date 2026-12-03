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

"""Demo: text-to-speech from an HTTP server, reached through an audio2_stream template."""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Engine name: (package, server executable). Each server's default port is the one its
# template, templates/tts/<engine>-http.json in audio2_stream, sends requests to.
SERVERS = {
    'piper': ('audio2_piper_tts', 'piper_tts_server'),
    'espeak': ('audio2_espeak_tts', 'espeak_tts_server'),
    'kitten': ('audio2_kitten_tts', 'kitten_tts_server'),
    'tiny': ('audio2_tiny_tts', 'tiny_tts_server'),
    'voca': ('audio2_voca_tts', 'voca_tts_server'),
}


def server_and_request(context):
    """Start the chosen engine's HTTP server, and send a request through its template."""
    engine = LaunchConfiguration('engine').perform(context)
    package, executable = SERVERS[engine]
    provider = f'{engine}-http'
    text = LaunchConfiguration('text').perform(context)
    voice = LaunchConfiguration('voice').perform(context)
    delay = float(LaunchConfiguration('request_delay').perform(context))

    server = Node(package=package, executable=executable, output='screen', emulate_tty=True)
    message = f"{{text: '{text}', provider: {{name: '{provider}', voice: '{voice}'}}}}"
    # The server must be listening before the request is sent, so wait request_delay seconds
    request = TimerAction(period=delay, actions=[
        LogInfo(msg=f'Requesting speech from provider {provider}'),
        ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                 '/tts_request', 'audio2_stream_msgs/msg/TtsRequest', message],
            output='log'),
    ])
    return [server, request]


def generate_launch_description():
    """Start audio2_play_node and a text-to-speech HTTP server, then request speech."""
    arguments = [
        DeclareLaunchArgument(
            'engine',
            default_value='piper',
            choices=list(SERVERS),
            description='Text-to-speech HTTP server to start; requests use provider '
                        '<engine>-http'),
        DeclareLaunchArgument(
            'text',
            default_value='This speech came from a web server.',
            description='Text to speak (no single quotes)'),
        DeclareLaunchArgument(
            'voice',
            default_value='',
            description="Voice, in the engine's own terms; empty for the server's default"),
        DeclareLaunchArgument(
            'request_delay',
            default_value='5.0',
            description='Seconds to wait for the server to start before requesting speech'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'audio2_play.launch.py'])),
        launch_arguments={'device_name': LaunchConfiguration('device_name')}.items())

    return LaunchDescription(
        arguments + [play_node, OpaqueFunction(function=server_and_request)])
