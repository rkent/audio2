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
Launch the microphone, speech-to-text and (optionally) recording nodes in one process.

The nodes are components in one container, so the captured audio reaches the speech-to-text and
record nodes without being serialized or copied between processes (intra-process
communication). Transcriptions are published on stt_result.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def make_container(context):
    """Start a container with the capture and speech-to-text nodes, and the record node."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)
    audio_topic = argument('audio_topic')
    intra_process = [{'use_intra_process_comms': True}]
    nodes = [
        ComposableNode(
            package='audio2_stream',
            plugin='audio2_stream::CaptureNode',
            name='audio2_capture_node',
            parameters=[{
                'device_name': argument('device_name'),
                'channels': 1,
                'samplerate': 16000,
                'audio_topic': audio_topic,
            }],
            extra_arguments=intra_process),
        ComposableNode(
            package='audio2_stream',
            plugin='audio2_stream::SttNode',
            name='audio2_stt_node',
            parameters=[{
                'audio_topic': audio_topic,
                'stt_default_provider': argument('provider'),
            }],
            extra_arguments=intra_process),
    ]
    if argument('record').lower() == 'true':
        nodes.append(ComposableNode(
            package='audio2_stream',
            plugin='audio2_stream::RecordNode',
            name='audio2_record_node',
            parameters=[{'audio_topics': [audio_topic]}],
            extra_arguments=intra_process))
    return [ComposableNodeContainer(
        name='audio2_container',
        namespace='',
        package='rclcpp_components',
        # Each node's callbacks still run one at a time, as in its own process
        executable='component_container_mt',
        composable_node_descriptions=nodes,
        output='screen',
        emulate_tty=True,
    )]


def generate_launch_description():
    """Start the container, with its main parameters available as launch arguments."""
    arguments = [
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Capture device; default is the system default'),
        DeclareLaunchArgument(
            'audio_topic',
            default_value='capture_audio_chunks',
            description='Topic of the captured audio'),
        DeclareLaunchArgument(
            'provider',
            default_value='whisper',
            description='Speech-to-text provider (engine); level reports bursts of sound, for '
                        'testing'),
        DeclareLaunchArgument(
            'record',
            default_value='false',
            description='Also record the captured audio, to audio2_recordings/'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=make_container)])
