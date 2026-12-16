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
Demo: echo cancellation, recorded with and without it from one take.

audio2_node loops a sound (a laser, by default) as background noise. Since audio2_node plays
it, the sound is in its echo reference, and cancellation should remove it from the microphone.
A separate audio2_play_node, in the talker namespace, then speaks a phrase. Its sound is not in
the reference, so to the canceller it is like a person in the room, and should be kept.

audio2_record_node records the microphone after echo cancellation and before it (the raw
topic), and the echo reference given to the canceller, from the same take, to three files of
the same length in record_dir. Run it with speakers the microphone can hear, not headphones,
with the microphone gain low enough that it does not clip (audio2_node warns if it does).
"""

from typing import List

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown,
                            TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# PlayFile.PLAY_LOOP
PLAY_LOOP = 1

# Namespace of the play node whose sound is not cancelled
TALKER = 'talker'

# The ~/shutdown services of the nodes: audio2_node (through its play node), audio2_record_node
# and the talker
SHUTDOWN_SERVICES = ['/audio2_play_node/shutdown', '/audio2_record_node/shutdown',
                     f'/{TALKER}/audio2_play_node/shutdown']


def publish_once(topic, message_type, fields):
    """Return a process that publishes one message once something subscribes to topic."""
    # `-w 1` waits for a subscriber before publishing
    return ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1', topic, message_type, fields],
        output='log')


def play_file_request(file, play_type):
    """Return a process asking audio2_node to play or stop file."""
    return publish_once('/play_file_local', 'audio2_stream_msgs/msg/PlayFile',
                        ["{path: '", file, f"', play_type: {play_type}}}"])


def stop_nodes(timeout):
    """
    Return actions that stop the nodes cleanly, and the action that starts stopping them.

    Launch would stop the nodes with SIGINT, which Windows does not support, so it kills them
    there, skipping their cleanup. Instead ask each node to exit through its ~/shutdown service,
    then shut launch down once they all have. Nodes still running after timeout seconds are
    stopped by launch as usual.
    """
    running = set()
    stopping = False

    def on_start(event, context):
        if isinstance(event.action, Node):
            running.add(event.action)

    def on_exit(event, context):
        running.discard(event.action)
        if stopping and not running:
            return [Shutdown(reason='echo test finished')]
        return None

    def start_stopping(context):
        nonlocal stopping
        stopping = True

    handlers = [RegisterEventHandler(OnProcessStart(on_start=on_start)),
                RegisterEventHandler(OnProcessExit(on_exit=on_exit))]
    stop = [
        OpaqueFunction(function=start_stopping),
        *[ExecuteProcess(cmd=['ros2', 'service', 'call', service, 'std_srvs/srv/Empty'],
                         output='log')
          for service in SHUTDOWN_SERVICES],
        TimerAction(period=timeout, actions=[
            LogInfo(msg=['Nodes still running ', timeout, ' seconds after the shutdown request: '
                         'stopping them']),
            Shutdown(reason='echo test finished, nodes did not exit'),
        ]),
    ]
    return handlers, stop


def generate_launch_description():
    """Start the nodes, loop the noise, speak the phrase, then stop and save the recordings."""
    noise_file = LaunchConfiguration('noise_file')
    phrase = LaunchConfiguration('phrase')
    settle = LaunchConfiguration('settle')
    speech_seconds = LaunchConfiguration('speech_seconds')
    record_dir = LaunchConfiguration('record_dir')
    device_name = LaunchConfiguration('device_name')
    stop_timeout = LaunchConfiguration('stop_timeout')

    arguments = [
        DeclareLaunchArgument(
            'noise_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('audio2_samples'), 'kenney', 'laser1.ogg']),
            description='Background sound, looped by audio2_node and so cancelled'),
        DeclareLaunchArgument(
            'phrase',
            default_value='The quick brown fox jumps over the lazy dog, while the lasers fire.',
            description='Phrase the talker speaks, which should not be cancelled'),
        DeclareLaunchArgument(
            'provider',
            default_value='piper',
            description='Text-to-speech provider of the talker'),
        DeclareLaunchArgument(
            'voice',
            default_value='en_US-joe-medium',
            description='Voice of the talker'),
        DeclareLaunchArgument(
            'settle',
            default_value='5.0',
            description='Seconds of background noise before the phrase, for the echo canceller '
                        'to adapt'),
        DeclareLaunchArgument(
            'speech_seconds',
            default_value='8.0',
            description='Seconds from the phrase request until the test stops: enough to '
                        'synthesize and speak it'),
        DeclareLaunchArgument(
            'record_dir',
            default_value='echo_test_recordings',
            description='Directory for the recordings, relative to where you launch from'),
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device of both play nodes ("default" for the system '
                        'default; it must mix them, as default, PipeWire and dmix do)'),
        DeclareLaunchArgument(
            'capture_device',
            default_value='default',
            description='Microphone ("default" for the system default)'),
        DeclareLaunchArgument(
            'echo_tail_ms',
            default_value='200',
            description='Length of echo to cancel, in milliseconds'),
        DeclareLaunchArgument(
            'echo_delay_ms',
            default_value='0.0',
            description='Extra delay between playing audio and hearing it, in milliseconds'),
        DeclareLaunchArgument(
            'stop_timeout',
            default_value='10.0',
            description='Seconds the nodes have to exit when the test finishes, before launch '
                        'stops them'),
    ]

    # Plays and cancels the noise; records the cancelled and raw microphone
    audio2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'play_capture.launch.py'])),
        launch_arguments={
            'device_name': device_name,
            'capture_device': LaunchConfiguration('capture_device'),
            'echo_cancel': 'true',
            'echo_tail_ms': LaunchConfiguration('echo_tail_ms'),
            'echo_delay_ms': LaunchConfiguration('echo_delay_ms'),
            'record': 'true',
            'record_pattern': [record_dir, '/{time}_{description}.wav'],
        }.items())

    # Speaks the phrase, outside audio2_node, so its sound is not cancelled. The provider is
    # loaded at startup, so the phrase is not delayed by loading its model.
    talker = Node(
        package='audio2_stream',
        executable='audio2_play_node',
        name='audio2_play_node',
        namespace=TALKER,
        # Explicit types, since launch otherwise parses values as YAML: the device "null"
        # would not arrive as a string, nor one provider as a list
        parameters=[{
            'device_name': ParameterValue(device_name, value_type=str),
            # Substitutions are joined into one string, so give the list as YAML text
            'tts_preload': ParameterValue(['[', LaunchConfiguration('provider'), ']'],
                                          value_type=List[str]),
        }],
        output='screen',
        emulate_tty=True,
    )

    noise_request = play_file_request(noise_file, PLAY_LOOP)
    phrase_request = publish_once(
        f'/{TALKER}/tts_request', 'audio2_stream_msgs/msg/TtsRequest',
        ["{text: '", phrase, "', provider: {name: '", LaunchConfiguration('provider'),
         "', voice: '", LaunchConfiguration('voice'), "'}}"])

    stop_handlers, stop = stop_nodes(stop_timeout)

    # Time each step from when the previous request was sent, not from launch: starting
    # `ros2 topic pub` and waiting for the subscriber takes a second or two
    after_noise = RegisterEventHandler(OnProcessExit(
        target_action=noise_request,
        on_exit=[
            LogInfo(msg=['Background noise playing; the phrase follows in ', settle,
                         ' seconds']),
            TimerAction(period=settle, actions=[
                LogInfo(msg=['Speaking: ', phrase]),
                phrase_request,
            ]),
        ]))
    after_phrase = RegisterEventHandler(OnProcessExit(
        target_action=phrase_request,
        on_exit=[
            TimerAction(period=speech_seconds, actions=[
                LogInfo(msg=['Done. Recordings, after and before echo cancellation, and the '
                             'reference: ', record_dir, '/*_Audio_capture_from_*.wav, ',
                             record_dir, '/*_Audio_capture_before_echo_cancellation_from_*.wav '
                             'and ', record_dir, '/*_Echo_reference_*.wav']),
                # Stopping the nodes ends the noise and closes the recordings
                *stop,
            ]),
        ]))

    return LaunchDescription(arguments + stop_handlers + [
        audio2, talker, noise_request, after_noise, after_phrase])
