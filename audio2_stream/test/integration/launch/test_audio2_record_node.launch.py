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

"""Launch test for audio2_record_node: streams published on topics end up in sound files."""

import array
import contextlib
import io
import math
import os
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest
import wave

from audio2_stream_msgs.msg import AudioChunk, RecordFile, StreamHeader

import domain_coordinator

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.node import Node

from unique_identifier_msgs.msg import UUID


# A ROS domain of the test's own, as in test_audio2_play_node.launch.py
_domain_reservation = contextlib.ExitStack()
DOMAIN_ID = _domain_reservation.enter_context(domain_coordinator.domain_id())

# Find only this computer's nodes. domain_coordinator gives each test a domain no other test on
# this computer uses, but DDS also finds nodes on other computers of the network, and another
# computer running these tests at the same time can use the same domain: its results would then
# arrive here. Humble names the setting ROS_LOCALHOST_ONLY; later distros, which warn that it is
# deprecated, ROS_AUTOMATIC_DISCOVERY_RANGE. Set here, before rclpy.init(), for this process, and
# passed to the node under test.
LOCALHOST_ENV = ({'ROS_LOCALHOST_ONLY': '1'} if os.environ.get('ROS_DISTRO') == 'humble'
                 else {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'})
os.environ.update(LOCALHOST_ENV)

# Where the node under test writes its recordings
RECORD_DIR = Path(tempfile.mkdtemp(prefix='audio2_record_test_'))
AUTO_TOPIC = 'auto_chunks'
COMMAND_TOPIC = 'commanded_chunks'
FRAMES = 480


def make_wav_chunk(samplerate, channels, frames):
    """Return a 16-bit PCM WAV file of a sine wave as bytes, like one AudioChunk's data."""
    frame_samples = []
    for frame in range(frames):
        value = int(8000 * math.sin(2 * math.pi * 440 * frame / samplerate))
        frame_samples.append(struct.pack('<h', value) * channels)
    buffer = io.BytesIO()
    with wave.open(buffer, 'wb') as wav:
        wav.setnchannels(channels)
        wav.setsampwidth(2)
        wav.setframerate(samplerate)
        wav.writeframes(b''.join(frame_samples))
    return buffer.getvalue()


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
    """Launch audio2_record_node, recording AUTO_TOPIC from startup into RECORD_DIR."""
    node_under_test = LaunchNode(
        package='audio2_stream',
        executable='audio2_record_node',
        name='audio2_record_node_test',
        parameters=[{
            'audio_topics': [AUTO_TOPIC],
            'auto_record': True,
            'file_pattern': str(RECORD_DIR / 'auto_{description}.wav'),
        }],
        additional_env={'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV},
        output='screen',
        emulate_tty=True,
    )
    return launch.LaunchDescription([node_under_test, ReadyToTest()]), {
        'node_under_test': node_under_test}


class TestAudio2RecordNode(unittest.TestCase):
    """Streams published to the node are recorded."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 in the node under test's domain."""
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Shutdown ROS 2."""
        rclpy.shutdown()

    def setUp(self):
        """Create a node to publish from."""
        self.test_node = Node('test_audio2_record')

    def tearDown(self):
        """Destroy the publishing node."""
        self.test_node.destroy_node()

    def wait_for_subscriber(self, publisher, topic):
        """Wait until the node under test subscribes to publisher's topic."""
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           f'audio2_record_node should subscribe to {topic}')

    def publish_stream(self, topic, description, samplerate, channels, chunks):
        """Publish a stream of chunks on topic, then its end-of-stream."""
        publisher = self.test_node.create_publisher(AudioChunk, topic, 100)
        self.wait_for_subscriber(publisher, topic)
        uuid = UUID(uuid=list(os.urandom(16)))
        data = array.array('B', make_wav_chunk(samplerate, channels, FRAMES))
        for sequence in range(1, chunks + 1):
            message = AudioChunk()
            message.header.uuid = uuid
            message.header.sequence = sequence
            message.header.description = description
            message.data = data
            publisher.publish(message)
            time.sleep(0.01)
        end_of_stream = AudioChunk()
        end_of_stream.header.uuid = uuid
        end_of_stream.header.sequence = StreamHeader.SEQUENCE_EOS
        publisher.publish(end_of_stream)

    def test_auto_record(self, proc_output, node_under_test):
        """A stream on an audio_topics topic is recorded from startup."""
        self.publish_stream(AUTO_TOPIC, 'auto stream', 16000, 1, 5)
        path = RECORD_DIR / 'auto_auto_stream.wav'
        proc_output.assertWaitFor(f'Closed {path}', process=node_under_test, timeout=10)
        self.assertEqual(wav_info(path), (16000, 1, 5 * FRAMES))

    def test_record_commands(self, proc_output, node_under_test):
        """RECORD_START records a topic to the given path, and RECORD_STOP ends it."""
        commands = self.test_node.create_publisher(RecordFile, 'record_file', 10)
        self.wait_for_subscriber(commands, 'record_file')
        path = RECORD_DIR / 'commanded.wav'
        commands.publish(RecordFile(path=str(path), topic=COMMAND_TOPIC,
                                    command=RecordFile.RECORD_START))
        proc_output.assertWaitFor(f'Recording topic {COMMAND_TOPIC}', process=node_under_test,
                                  timeout=10)
        self.publish_stream(COMMAND_TOPIC, 'commanded', 48000, 2, 4)
        proc_output.assertWaitFor(f'Closed {path}', process=node_under_test, timeout=10)
        self.assertEqual(wav_info(path), (48000, 2, 4 * FRAMES))

        commands.publish(RecordFile(topic=COMMAND_TOPIC, command=RecordFile.RECORD_STOP))
        proc_output.assertWaitFor(f'Stopped recording topic {COMMAND_TOPIC}',
                                  process=node_under_test, timeout=10)


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):
    """The node exits cleanly."""

    def test_exit_code(self, proc_info, node_under_test):
        """Verify that the node exits with code 0 or SIGINT."""
        from launch_testing.asserts import assertExitCodes
        allowed = [0, -2]
        if sys.platform == 'win32':
            allowed.append(1)
        assertExitCodes(proc_info, allowed, process=node_under_test)
