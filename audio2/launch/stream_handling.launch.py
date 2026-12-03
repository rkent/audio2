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
Demo: how audio2_play_node handles a stream that arrives while others play.

Plays a timed sequence of sound effects from audio2_samples, each with a different
StreamHeader.HANDLE_* value, logging what you should hear as each one is requested. Only
audio2_stream and audio2_samples are needed: no text-to-speech.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

MIX, MUTE, QUEUE, CANCEL, IGNORE = range(5)

# (seconds after launch, sound in audio2_samples/kenney, handle, what to listen for).
# spaceEngineLow_002.ogg is a 5 second engine rumble, the background for the other sounds,
# which last about a second each.
STEPS = [
    (3.0, 'spaceEngineLow_002.ogg', MIX, 'MIX: an engine rumble starts (5 seconds)'),
    (4.0, 'laser1.ogg', MIX, 'MIX: a laser plays over the engine'),
    (5.5, 'congratulations.ogg', MUTE,
     'MUTE: a jingle silences the engine, which is heard again when the jingle ends'),
    (7.0, 'forceField_000.ogg', QUEUE, 'QUEUE: a force field waits for the engine to finish'),
    (7.2, 'impactMetal_003.ogg', QUEUE, 'QUEUE: a metal impact waits for the force field'),
    (12.0, 'spaceEngineLow_002.ogg', MIX, 'MIX: the engine starts again'),
    (13.0, 'laser1.ogg', IGNORE, 'IGNORE: a laser is not played, since the engine is playing'),
    (14.5, 'switch34.ogg', CANCEL, 'CANCEL: a switch click stops the engine'),
    (16.0, 'congratulations.ogg', MIX, 'Done: press Ctrl-C to exit'),
]


def generate_launch_description():
    """Start audio2_play_node, then send each step's PlayFile request at its time."""
    arguments = [
        DeclareLaunchArgument(
            'device_name',
            default_value='default',
            description='Playback device ("default" for the system default)'),
    ]

    play_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('audio2_stream'), 'launch', 'audio2_play.launch.py'])),
        launch_arguments={'device_name': LaunchConfiguration('device_name')}.items())

    steps = []
    for when, sound, handle, description in STEPS:
        path = PathJoinSubstitution([FindPackageShare('audio2_samples'), 'kenney', sound])
        steps.append(TimerAction(period=when, actions=[
            LogInfo(msg=description),
            ExecuteProcess(
                cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                     '/play_file_local', 'audio2_stream_msgs/msg/PlayFile',
                     ["{path: '", path, f"', handle: {handle}}}"]],
                output='log'),
        ]))

    return LaunchDescription(arguments + [play_node] + steps)
