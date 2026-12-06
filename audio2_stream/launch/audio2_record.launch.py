"""Launch audio2_record_node, recording audio streamed on topics to sound files."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_node(context):
    """Start audio2_record_node with the launch arguments as its parameters."""
    topics = [topic.strip() for topic in
              LaunchConfiguration('audio_topics').perform(context).split(',') if topic.strip()]
    return [Node(
        package='audio2_stream',
        executable='audio2_record_node',
        name='audio2_record_node',
        parameters=[{
            'audio_topics': topics,
            'auto_record': LaunchConfiguration('auto_record').perform(context).lower() == 'true',
            'file_pattern': LaunchConfiguration('file_pattern').perform(context),
            'max_seconds': float(LaunchConfiguration('max_seconds').perform(context)),
            'split_seconds': float(LaunchConfiguration('split_seconds').perform(context)),
        }],
        output='screen',
        emulate_tty=True,
    )]


def generate_launch_description():
    """Start audio2_record_node, with its parameters available as launch arguments."""
    arguments = [
        DeclareLaunchArgument(
            'audio_topics',
            default_value='captured_audio_chunks',
            description='Topics to record, separated by commas'),
        DeclareLaunchArgument(
            'auto_record',
            default_value='true',
            description='Record audio_topics from startup; if false, wait for RecordFile '
                        'commands on record_file'),
        DeclareLaunchArgument(
            'file_pattern',
            default_value='audio2_recordings/{time}_{description}.wav',
            description='File name pattern; placeholders {time}, {description}, {uuid}, {n}; '
                        'the extension (.wav, .flac, .ogg, .opus, .mp3) chooses the format'),
        DeclareLaunchArgument(
            'max_seconds',
            default_value='0.0',
            description='Most audio recorded from each stream in seconds, over all its files; '
                        '0 for no limit'),
        DeclareLaunchArgument(
            'split_seconds',
            default_value='0.0',
            description='Longest file in seconds, a longer stream continuing in a new file; '
                        '0 for no limit'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=make_node)])
