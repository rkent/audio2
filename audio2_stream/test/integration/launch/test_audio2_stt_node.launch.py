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

"""Launch test for audio2_stt_node: bursts of sound in a stream are reported as SttResult."""

import array
import contextlib
import io
import math
import os
import struct
import sys
import time
import unittest
import wave

from audio2_stream_msgs.msg import AudioChunk, StreamHeader, SttResult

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

AUDIO_TOPIC = 'stt_test_chunks'
SAMPLERATE = 48000
FRAMES = 480  # 10 ms


def make_wav_chunk(amplitude):
    """Return 10 ms of a 440 Hz sine as a 16-bit PCM WAV file, like one AudioChunk's data."""
    samples = [int(amplitude * 32767 * math.sin(2 * math.pi * 440 * frame / SAMPLERATE))
               for frame in range(FRAMES)]
    buffer = io.BytesIO()
    with wave.open(buffer, 'wb') as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(SAMPLERATE)
        wav.writeframes(struct.pack(f'<{FRAMES}h', *samples))
    return buffer.getvalue()


def generate_test_description():
    """Launch audio2_stt_node with the level engine, listening to AUDIO_TOPIC."""
    node_under_test = LaunchNode(
        package='audio2_stream',
        executable='audio2_stt_node',
        name='audio2_stt_node_test',
        parameters=[{
            'audio_topic': AUDIO_TOPIC,
            'stt_default_provider': 'level',
        }],
        additional_env={'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV},
        output='screen',
        emulate_tty=True,
    )
    return launch.LaunchDescription([node_under_test, ReadyToTest()]), {
        'node_under_test': node_under_test}


class TestAudio2SttNode(unittest.TestCase):
    """A stream published to the node is transcribed."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 in the node under test's domain."""
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Shutdown ROS 2."""
        rclpy.shutdown()

    def setUp(self):
        """Create a node to publish from and receive results with."""
        self.test_node = Node('test_audio2_stt')
        self.results = []
        self.test_node.create_subscription(SttResult, 'stt_result', self.results.append, 10)

    def tearDown(self):
        """Destroy the test node."""
        self.test_node.destroy_node()

    def test_bursts_are_reported(self, proc_output, node_under_test):
        """Two bursts of tone give two final results, with the stream's UUID and times."""
        publisher = self.test_node.create_publisher(AudioChunk, AUDIO_TOPIC, 100)
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           f'audio2_stt_node should subscribe to {AUDIO_TOPIC}')

        uuid = UUID(uuid=list(os.urandom(16)))
        silence = array.array('B', make_wav_chunk(0.0))
        tone = array.array('B', make_wav_chunk(0.3))
        # 0.3 s silence, 0.5 s tone, 0.5 s silence, 0.3 s tone, 0.5 s silence
        pattern = [silence] * 30 + [tone] * 50 + [silence] * 50 + [tone] * 30 + [silence] * 50
        for sequence, data in enumerate(pattern, start=1):
            message = AudioChunk()
            message.header.uuid = uuid
            message.header.sequence = sequence
            message.header.description = 'stt test'
            message.header.chunk_start_time.sec = 1000
            message.data = data
            publisher.publish(message)
            time.sleep(0.002)
        end_of_stream = AudioChunk()
        end_of_stream.header.uuid = uuid
        end_of_stream.header.sequence = StreamHeader.SEQUENCE_EOS
        publisher.publish(end_of_stream)

        deadline = time.time() + 10.0
        while len(self.results) < 2 and time.time() < deadline:
            rclpy.spin_once(self.test_node, timeout_sec=0.1)
        self.assertEqual(len(self.results), 2, [r.text for r in self.results])
        for result in self.results:
            self.assertTrue(result.text.startswith('[sound '), result.text)
            self.assertTrue(result.is_final)
            self.assertEqual(result.provider, 'level')
            self.assertEqual(result.description, 'stt test')
            self.assertEqual(list(result.stream_uuid.uuid), list(uuid.uuid))
        first = self.results[0]
        start = first.start_time.sec + first.start_time.nanosec * 1e-9
        self.assertAlmostEqual(start, 1000.3, delta=0.05)
        proc_output.assertWaitFor('Finished transcribing <stt test>', process=node_under_test,
                                  timeout=10)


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
