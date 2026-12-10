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
Demo: speech-to-text of the microphone, through WhisperLiveKit's HTTP server.

As stt.launch.py, but audio2_stt_node sends each utterance it hears to audio2_wlk_stt's
wlk_stt_server, which this file starts on http://127.0.0.1:8000: the wlk provider, one of the
HTTP providers of audio2_stt_node. In order:

1. wlk_stt_server loads its model, downloading it first if need be (which can take a while);
2. once it listens, audio2_node captures the microphone, and audio2_stt_node transcribes it.
   What it hears is logged, and published as SttResult messages on stt_result:

    ros2 topic echo /stt_result

The server can be tried on its own too, with a sound file:

    curl 127.0.0.1:8000/v1/audio/transcriptions -F file=@speech.wav \
        -F response_format=verbose_json

WhisperLiveKit needs Python 3.11 to 3.13, so this demo runs on jazzy and kilted, but not humble
(Python 3.10) or lyrical and rolling (Python 3.14). It is tested on jazzy.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Where the wlk provider's template (audio2_stream's templates/stt/wlk.json) sends its requests
HOST = '127.0.0.1'
PORT = 8000
READY = 'wlk_stt_server listening'

# Launch arguments passed on to stt.launch.py
STT_ARGUMENTS = ['capture_device', 'device_name', 'echo_cancel', 'audio_topic', 'language',
                 'partial_interval']


def start(context):
    """Start the server, then, once it listens, the nodes."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    server = Node(
        package='audio2_wlk_stt',
        executable='wlk_stt_server',
        name='wlk_stt_server',
        output='screen',
        # A terminal, so that the server's output is not held in a buffer: its line saying it
        # listens starts the nodes
        emulate_tty=True,
        parameters=[{
            'host': HOST,
            'port': PORT,
            'model': argument('model'),
            'language': argument('language'),
            'backend': argument('backend'),
            'device': argument('device'),
            'model_cache_dir': argument('cache_dir'),
        }])
    started = []

    def on_server_output(event):
        if started or READY not in event.text.decode(errors='replace'):
            return None
        started.append(True)
        return [
            LogInfo(msg=f'wlk_stt_server is listening on {HOST}:{PORT}; starting the nodes'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare('audio2'), 'launch',
                                          'stt.launch.py'])),
                launch_arguments=[('provider', 'wlk')] +
                [(name, LaunchConfiguration(name)) for name in STT_ARGUMENTS]),
        ]

    return [
        LogInfo(msg=f'Starting wlk_stt_server with model {argument("model")}'),
        RegisterEventHandler(OnProcessIO(target_action=server,
                                         on_stdout=on_server_output,
                                         on_stderr=on_server_output)),
        RegisterEventHandler(OnProcessExit(
            target_action=server,
            on_exit=[Shutdown(reason='wlk_stt_server exited')])),
        server,
    ]


def generate_launch_description():
    """Start wlk_stt_server, then audio2_node and audio2_stt_node."""
    arguments = [
        DeclareLaunchArgument(
            'model', default_value='base',
            description='Whisper model for the server, such as tiny.en, base or small'),
        DeclareLaunchArgument(
            'backend', default_value='',
            description='WhisperLiveKit backend, such as faster-whisper; empty for its default'),
        DeclareLaunchArgument(
            'device', default_value='cpu',
            description='cpu, or auto to use a GPU if torch has one'),
        DeclareLaunchArgument(
            'cache_dir', default_value='.cache/whisperlivekit',
            description='Folder of downloaded models, as the model_cache_dir parameter'),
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
            'language', default_value='',
            description='Language of the speech, such as en; empty to detect it (which '
                        'WhisperLiveKit does only after 2 s of speech)'),
        DeclareLaunchArgument(
            'partial_interval', default_value='',
            description='Seconds between partial results of speech still going on; empty for '
                        'none. Each sends all the speech so far to the server'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=start)])
