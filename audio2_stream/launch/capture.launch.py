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

"""Launch audio2_capture_node, capturing from the default audio device."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start audio2_capture_node, with its parameters available as launch arguments."""
    arguments = [
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Capture device: "default" for the system default; on Linux an ALSA '
                        'device name, on Windows part of a device name or its endpoint ID'),
        DeclareLaunchArgument(
            'channels',
            default_value='1',
            description='Number of channels to capture'),
        DeclareLaunchArgument(
            'samplerate',
            default_value='48000',
            description='Capture sample rate in Hz'),
        DeclareLaunchArgument(
            'stream_queue_frames',
            default_value='480',
            description='Frames per audio chunk in a stream'),
        DeclareLaunchArgument(
            'device_period_ms',
            default_value='20.0',
            description='Device period in milliseconds (20, a whole number of frames at the usual '
                        'rates); 0 for 1024 frames at any sample rate'),
        DeclareLaunchArgument(
            'device_buffer_periods',
            default_value='4',
            description='Device buffer length, in periods (2 to 32)'),
        DeclareLaunchArgument(
            'audio_topic',
            default_value='capture_audio_chunks',
            description='Topic the captured audio chunks are published on'),
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='Start capturing as soon as the node starts'),
    ]

    capture_node = Node(
        package='audio2_stream',
        executable='audio2_capture_node',
        name='audio2_capture_node',
        # Explicit types, since launch otherwise parses values as YAML: a device named
        # "null" or "on" would not arrive as a string
        parameters=[{
            'device_name': ParameterValue(LaunchConfiguration('device_name'), value_type=str),
            'channels': ParameterValue(LaunchConfiguration('channels'), value_type=int),
            'samplerate': ParameterValue(LaunchConfiguration('samplerate'), value_type=int),
            'stream_queue_frames': ParameterValue(
                LaunchConfiguration('stream_queue_frames'), value_type=int),
            'device_period_ms': ParameterValue(
                LaunchConfiguration('device_period_ms'), value_type=float),
            'device_buffer_periods': ParameterValue(
                LaunchConfiguration('device_buffer_periods'), value_type=int),
            'audio_topic': ParameterValue(LaunchConfiguration('audio_topic'), value_type=str),
            'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool),
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription(arguments + [capture_node])
