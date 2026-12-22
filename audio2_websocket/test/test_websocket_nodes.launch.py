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

"""A file streamed by a play-remote node over a WebSocket is recorded whole by a record node."""

import contextlib
import math
import os
from pathlib import Path
import socket
import struct
import sys
import tempfile
import time
import unittest
import wave

from audio2_stream_msgs.msg import PlayFile

import domain_coordinator

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.node import Node


_domain_reservation = contextlib.ExitStack()
DOMAIN_ID = _domain_reservation.enter_context(domain_coordinator.domain_id())
# Find only this computer's nodes, as in audio2_stream's tests
LOCALHOST_ENV = ({'ROS_LOCALHOST_ONLY': '1'} if os.environ.get('ROS_DISTRO') == 'humble'
                 else {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'})
os.environ.update(LOCALHOST_ENV)


def free_port():
    """Return a TCP port that nothing listens on now."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(('127.0.0.1', 0))
        return probe.getsockname()[1]


PORT = free_port()
WORK_DIR = Path(tempfile.mkdtemp(prefix='audio2_websocket_test_'))
SOURCE_PATH = WORK_DIR / 'source.wav'
RECORD_PATH = WORK_DIR / 'recorded.wav'
RATE = 48000
FRAMES = 24000  # 0.5 s


def write_source():
    """Write 0.5 s of a 440 Hz stereo sine, 16-bit, to SOURCE_PATH."""
    samples = []
    for frame in range(FRAMES):
        value = int(0.3 * 32767 * math.sin(2 * math.pi * 440 * frame / RATE))
        samples.extend([value, value])
    with wave.open(str(SOURCE_PATH), 'wb') as source:
        source.setnchannels(2)
        source.setsampwidth(2)
        source.setframerate(RATE)
        source.writeframes(struct.pack(f'<{len(samples)}h', *samples))


def wav_info(path):
    """Return (samplerate, channels, frames) of a WAV file, including float WAV files."""
    data = Path(path).read_bytes()
    position = 12
    samplerate = channels = block_align = frames = None
    while position + 8 <= len(data):
        chunk_id, size = struct.unpack('<4sI', data[position:position + 8])
        body = data[position + 8:position + 8 + size]
        if chunk_id == b'fmt ':
            _, channels, samplerate, _, block_align = struct.unpack('<HHIIH', body[:14])
        elif chunk_id == b'data':
            frames = size // block_align
        position += 8 + size + (size & 1)
    return samplerate, channels, frames


def generate_test_description():
    """Launch a record node that serves a WebSocket, and a play-remote node that connects."""
    write_source()
    env = {'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV}
    record = LaunchNode(
        package='audio2_stream',
        executable='audio2_record_node',
        parameters=[{
            'audio_transport': 'websocket',
            'audio_topics': [f'serve://127.0.0.1:{PORT}/record'],
            'file_pattern': str(RECORD_PATH),
        }],
        additional_env=env, output='screen', emulate_tty=True)
    play_remote = LaunchNode(
        package='audio2_stream',
        executable='audio2_play_remote_node',
        parameters=[{'audio_transport': 'websocket'}],
        additional_env=env, output='screen', emulate_tty=True)
    return launch.LaunchDescription([record, play_remote, ReadyToTest()]), {
        'record': record, 'play_remote': play_remote}


class TestWebSocketNodes(unittest.TestCase):
    """Audio crosses a WebSocket between two nodes whole."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 in the nodes' domain."""
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Shut down ROS 2."""
        rclpy.shutdown()

    def setUp(self):
        """Create a node to send commands from."""
        self.node = Node('test_websocket_nodes')

    def tearDown(self):
        """Destroy the test node."""
        self.node.destroy_node()

    def test_stream_over_websocket(self, proc_output, record):
        """The play-remote node's first stream, sent as it connects, is recorded whole."""
        proc_output.assertWaitFor(f'serving audio chunks on 127.0.0.1:{PORT}', process=record,
                                  timeout=10)
        publisher = self.node.create_publisher(PlayFile, 'play_file_remote', 10)
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0)
        publisher.publish(PlayFile(path=str(SOURCE_PATH),
                                   topic=f'ws://127.0.0.1:{PORT}/record'))

        deadline = time.time() + 15.0
        while time.time() < deadline:
            if RECORD_PATH.exists() and wav_info(RECORD_PATH) == (RATE, 2, FRAMES):
                break
            time.sleep(0.1)
        self.assertTrue(RECORD_PATH.exists(), f'no recording among {list(WORK_DIR.iterdir())}')
        self.assertEqual(wav_info(RECORD_PATH), (RATE, 2, FRAMES))


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):
    """The nodes exit cleanly."""

    def test_exit_code(self, proc_info, record, play_remote):
        """Verify that each node exits with code 0 or SIGINT."""
        from launch_testing.asserts import assertExitCodes
        allowed = [0, -2]
        if sys.platform == 'win32':
            allowed.append(1)
        assertExitCodes(proc_info, allowed, process=record)
        assertExitCodes(proc_info, allowed, process=play_remote)
