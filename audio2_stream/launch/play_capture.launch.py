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
Launch audio2_node: playback and capture in one process, with echo cancellation.

The microphone audio is published without the sound this node plays (text-to-speech, sound
files, streamed audio), so speakers can be used near the microphone. With record:=true, an
audio2_record_node also saves it, and the audio before echo cancellation, to files.
"""

import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


# Launch arguments: (name, default, description, type, node, parameter). Both nodes run in one
# process and share parameter names such as device_name, so each argument goes to one node.
ARGUMENTS = [
    ('device_name', 'default',
     'Playback device: "default" for the system default; on Linux an ALSA device name, on '
     'Windows part of a device name or its endpoint ID',
     str, 'audio2_play_node', 'device_name'),
    ('capture_device', 'default', 'Capture device, named as for device_name',
     str, 'audio2_capture_node', 'device_name'),
    ('channels', '1', 'Number of channels to capture',
     int, 'audio2_capture_node', 'channels'),
    ('samplerate', '48000', "Capture sample rate in Hz, also the echo canceller's rate",
     int, 'audio2_capture_node', 'samplerate'),
    ('audio_topic', 'captured_audio_chunks', 'Topic the captured audio chunks are published on',
     str, 'audio2_capture_node', 'audio_topic'),
    ('echo_cancel', 'true', 'Cancel the echo of the audio this node plays',
     bool, 'audio2_capture_node', 'echo_cancel'),
    ('echo_tail_ms', '200', 'Length of echo to cancel, in milliseconds',
     int, 'audio2_capture_node', 'echo_tail_ms'),
    ('echo_delay_ms', '0.0',
     'Extra delay, in milliseconds, between playing audio and hearing it, beyond what the '
     'device reports',
     float, 'audio2_capture_node', 'echo_delay_ms'),
    ('noise_suppress', 'false', 'Also suppress stationary noise in the captured audio',
     bool, 'audio2_capture_node', 'noise_suppress'),
    ('raw_audio_topic', '',
     'Topic for the captured audio before echo cancellation, empty for none (raw_audio_chunks '
     'when record is true)',
     str, 'audio2_capture_node', 'raw_audio_topic'),
    ('reference_audio_topic', '',
     'Topic for the echo reference given to the canceller, for checking its timing; empty for '
     'none (echo_reference_chunks when record is true)',
     str, 'audio2_capture_node', 'reference_audio_topic'),
    ('log_frames', 'false', 'Log every audio chunk of both nodes',
     bool, None, 'log_frames'),
]


def to_type(value, value_type):
    """Convert a launch argument string to a parameter value of value_type."""
    if value_type is bool:
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return value_type(value)


# Arguments for recording, which go to an audio2_record_node rather than to audio2_node
RECORD_ARGUMENTS = [
    ('record', 'false',
     'Also record the captured audio, the audio before echo cancellation, and the echo '
     'reference, to files'),
    ('record_pattern', 'audio2_recordings/{time}_{description}.wav',
     'File name pattern for recordings (see audio2_record_node)'),
]


def make_node(context):
    """Start audio2_node with a parameter file giving each node its own parameters."""
    parameters = {'audio2_play_node': {}, 'audio2_capture_node': {}}
    for name, _, _, value_type, node, parameter in ARGUMENTS:
        value = to_type(LaunchConfiguration(name).perform(context), value_type)
        for target in ([node] if node else parameters.keys()):
            parameters[target][parameter] = value
    capture = parameters['audio2_capture_node']
    record = to_type(LaunchConfiguration('record').perform(context), bool)
    if record and capture['echo_cancel']:
        if not capture['raw_audio_topic']:
            capture['raw_audio_topic'] = 'raw_audio_chunks'
        if not capture['reference_audio_topic']:
            capture['reference_audio_topic'] = 'echo_reference_chunks'
    with tempfile.NamedTemporaryFile(
            mode='w', prefix='audio2_node_', suffix='.yaml', delete=False) as f:
        yaml.dump({node: {'ros__parameters': values} for node, values in parameters.items()}, f)
    nodes = [Node(
        package='audio2_stream',
        executable='audio2_node',
        parameters=[f.name],
        output='screen',
        emulate_tty=True,
    )]
    if record:
        topics = [capture['audio_topic']]
        if capture['echo_cancel']:
            topics += [capture[topic] for topic in ('raw_audio_topic', 'reference_audio_topic')
                       if capture[topic]]
        nodes.append(Node(
            package='audio2_stream',
            executable='audio2_record_node',
            name='audio2_record_node',
            parameters=[{
                'audio_topics': topics,
                'file_pattern': LaunchConfiguration('record_pattern').perform(context),
                'log_frames': parameters['audio2_play_node']['log_frames'],
            }],
            output='screen',
            emulate_tty=True,
        ))
    return nodes


def generate_launch_description():
    """Start audio2_node, with its parameters available as launch arguments."""
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description, _, _, _ in ARGUMENTS
    ] + [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description in RECORD_ARGUMENTS
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=make_node)])
