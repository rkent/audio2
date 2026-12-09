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
Demo: speech-to-text of the microphone, through whisper.cpp's HTTP server.

As stt.launch.py, but audio2_stt_node sends each utterance it hears to whisper.cpp's server,
whisper-server, which this file starts on http://127.0.0.1:8080: the whisper_server provider,
one of the HTTP providers of audio2_stt_node. In order:

1. the model is found, or downloaded into .cache/whisper_cpp, by audio2_whisper_stt's
   download_models, as the whisper engine finds it;
2. whisper-server (from whisper_cpp_vendor) loads it, and listens;
3. then audio2_node captures the microphone, and audio2_stt_node transcribes it. What it hears
   is logged, and published as SttResult messages on stt_result:

    ros2 topic echo /stt_result

The server can be tried on its own too, with a sound file:

    curl 127.0.0.1:8080/inference -F file=@speech.wav -F response_format=json
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import ExecutableInPackage, FindPackageShare

# Where the whisper_server provider's template (audio2_stream's templates/stt/whisper_server.json)
# sends its requests
HOST = '127.0.0.1'
PORT = '8080'
READY = 'whisper server listening'

# Launch arguments passed on to stt.launch.py
STT_ARGUMENTS = ['capture_device', 'device_name', 'echo_cancel', 'audio_topic', 'language',
                 'partial_interval']


def start(context):
    """Find the model, then start the server, then, once it listens, the nodes."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    model = argument('model')
    language = argument('language')
    command = [ExecutableInPackage('download_models', 'audio2_whisper_stt'),
               '--cache-dir', argument('cache_dir')]
    if model:
        command.append(model)
    download = ExecuteProcess(cmd=command, name='download_models', output='screen')
    # download_models prints "NAME: PATH" for the model it found or downloaded
    found = {}

    def on_download_output(event):
        for line in event.text.decode(errors='replace').splitlines():
            name, separator, path = line.partition(': ')
            if separator and 'path' not in found and (not model or name == model):
                found['path'] = path.strip()

    def on_download_exit(event, _context):
        if event.returncode != 0 or 'path' not in found:
            return [Shutdown(reason='the whisper model could not be found or downloaded')]
        path = found['path']
        # English-only models (NAME.en) know only English; others detect the language
        server_language = language or ('en' if '.en.' in path or path.endswith('.en.bin')
                                       else 'auto')
        server = ExecuteProcess(
            cmd=[ExecutableInPackage('whisper-server', 'whisper_cpp_vendor'),
                 '-m', path, '--host', HOST, '--port', PORT,
                 '-t', argument('threads'), '-l', server_language],
            name='whisper_server',
            output='screen',
            # A terminal, so that the server's output is not held in a buffer: its line saying
            # it listens starts the nodes
            emulate_tty=True)
        started = []

        def on_server_output(event):
            if started or READY not in event.text.decode(errors='replace'):
                return None
            started.append(True)
            return [
                LogInfo(msg=f'whisper-server is listening on {HOST}:{PORT}; starting the nodes'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        PathJoinSubstitution([FindPackageShare('audio2'), 'launch',
                                              'stt.launch.py'])),
                    launch_arguments=[('provider', 'whisper_server')] +
                    [(name, LaunchConfiguration(name)) for name in STT_ARGUMENTS]),
            ]

        return [
            LogInfo(msg=f'Starting whisper-server with {path}'),
            RegisterEventHandler(OnProcessIO(target_action=server,
                                             on_stdout=on_server_output,
                                             on_stderr=on_server_output)),
            RegisterEventHandler(OnProcessExit(
                target_action=server,
                on_exit=[Shutdown(reason='whisper-server exited')])),
            server,
        ]

    return [
        RegisterEventHandler(OnProcessIO(target_action=download,
                                         on_stdout=on_download_output)),
        RegisterEventHandler(OnProcessExit(target_action=download, on_exit=on_download_exit)),
        download,
    ]


def generate_launch_description():
    """Start whisper-server, then audio2_node and audio2_stt_node."""
    arguments = [
        DeclareLaunchArgument(
            'model', default_value='',
            description='Whisper model for the server: a name such as base.en or small, or the '
                        'path of a ggml model file. Empty for the default of the whisper engine '
                        '(base.en, or the model whisper_cpp_vendor installed)'),
        DeclareLaunchArgument(
            'cache_dir', default_value='.cache/whisper_cpp',
            description='Folder of downloaded models, as the whisper.cache_dir parameter'),
        DeclareLaunchArgument(
            'threads', default_value='4',
            description='Threads the server transcribes with'),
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
            description='Language of the speech, such as en; empty for en with an English-only '
                        'model, and otherwise to detect it'),
        DeclareLaunchArgument(
            'partial_interval', default_value='',
            description='Seconds between partial results of speech still going on; empty for '
                        'none. Each sends all the speech so far to the server'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=start)])
