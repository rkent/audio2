"""
Launch audio2_node: playback and capture in one process, with echo cancellation.

The microphone audio is published without the sound this node plays (text-to-speech, sound
files, streamed audio), so speakers can be used near the microphone.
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
    ('log_frames', 'false', 'Log every audio chunk of both nodes',
     bool, None, 'log_frames'),
]


def to_type(value, value_type):
    """Convert a launch argument string to a parameter value of value_type."""
    if value_type is bool:
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return value_type(value)


def make_node(context):
    """Start audio2_node with a parameter file giving each node its own parameters."""
    parameters = {'audio2_play_node': {}, 'audio2_capture_node': {}}
    for name, _, _, value_type, node, parameter in ARGUMENTS:
        value = to_type(LaunchConfiguration(name).perform(context), value_type)
        for target in ([node] if node else parameters.keys()):
            parameters[target][parameter] = value
    with tempfile.NamedTemporaryFile(
            mode='w', prefix='audio2_node_', suffix='.yaml', delete=False) as f:
        yaml.dump({node: {'ros__parameters': values} for node, values in parameters.items()}, f)
    return [Node(
        package='audio2_stream',
        executable='audio2_node',
        parameters=[f.name],
        output='screen',
        emulate_tty=True,
    )]


def generate_launch_description():
    """Start audio2_node, with its parameters available as launch arguments."""
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description, _, _, _ in ARGUMENTS
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=make_node)])
