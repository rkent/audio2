"""Launch audio2_stt_node, transcribing audio streamed on a topic with a speech-to-text engine."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_node(context):
    """Start audio2_stt_node with the launch arguments as its parameters."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)
    return [Node(
        package='audio2_stream',
        executable='audio2_stt_node',
        name='audio2_stt_node',
        parameters=[{
            'audio_topic': argument('audio_topic'),
            'stt_default_provider': argument('provider'),
            'stt_model': argument('model'),
            'stt_language': argument('language'),
            'stt_preload': argument('preload').lower() == 'true',
            'log_frames': argument('log_frames').lower() == 'true',
        }],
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
            description='Model for the engine, empty for its default (whisper: base.en)'),
        DeclareLaunchArgument(
            'language',
            default_value='',
            description='Language of the speech, such as en; empty for the engine default'),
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
