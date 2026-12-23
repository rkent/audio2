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

"""Launch test for audio2_tts_node: the speech of a TtsRequest arrives as audio chunks."""

import contextlib
import os
import sys
import time
import unittest

from audio2_stream_msgs.msg import AudioChunk, StreamHeader, TtsProvider, TtsRequest

import domain_coordinator

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


# A ROS domain of the test's own, as in test_audio2_play_node.launch.py
_domain_reservation = contextlib.ExitStack()
DOMAIN_ID = _domain_reservation.enter_context(domain_coordinator.domain_id())

# Find only this computer's nodes, as in test_audio2_record_node.launch.py
LOCALHOST_ENV = ({'ROS_LOCALHOST_ONLY': '1'} if os.environ.get('ROS_DISTRO') == 'humble'
                 else {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'})
os.environ.update(LOCALHOST_ENV)

TTS_TOPIC = 'tts_chunks'
FRAME_ID = 'test_speaker'
FRAMES = 480
# The tone engine's audio (src/plugins/ToneEngine.cpp): 8000 Hz mono, a 0.15 s beep and a
# 0.05 s gap for each word
TONE_SAMPLERATE = 8000
TONE_WORD_FRAMES = int(0.2 * TONE_SAMPLERATE)


def generate_test_description():
    """Launch audio2_tts_node, sending speech to TTS_TOPIC."""
    node_under_test = LaunchNode(
        package='audio2_stream',
        executable='audio2_tts_node',
        name='audio2_tts_node_test',
        parameters=[{
            'tts_topic': TTS_TOPIC,
            'frame_id': FRAME_ID,
            'stream_queue_frames': FRAMES,
        }],
        additional_env={'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV},
        output='screen',
        emulate_tty=True,
    )
    return launch.LaunchDescription([node_under_test, ReadyToTest()]), {
        'node_under_test': node_under_test}


class TestAudio2TtsNode(unittest.TestCase):
    """TtsRequests become streams of audio chunks."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 in the node under test's domain."""
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Shutdown ROS 2."""
        rclpy.shutdown()

    def setUp(self):
        """Create a node to send requests and receive chunks."""
        self.test_node = Node('test_audio2_tts')
        self.chunks = []
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.subscription = self.test_node.create_subscription(
            AudioChunk, TTS_TOPIC, self.chunks.append, qos)
        self.requests = self.test_node.create_publisher(TtsRequest, 'tts_request_remote', 10)

    def tearDown(self):
        """Destroy the test node."""
        self.test_node.destroy_node()

    def wait_for_node(self):
        """Wait until the node under test subscribes to requests and publishes chunks."""
        deadline = time.time() + 10.0
        while ((self.requests.get_subscription_count() == 0 or
                self.subscription_publishers() == 0) and time.time() < deadline):
            rclpy.spin_once(self.test_node, timeout_sec=0.1)
        self.assertGreater(self.requests.get_subscription_count(), 0,
                           'audio2_tts_node should subscribe to tts_request_remote')
        self.assertGreater(self.subscription_publishers(), 0,
                           f'audio2_tts_node should publish to {TTS_TOPIC} from startup')

    def subscription_publishers(self):
        """Return the number of publishers to TTS_TOPIC."""
        return self.test_node.count_publishers(TTS_TOPIC)

    def request(self, text, provider_name, voice='', handle=StreamHeader.HANDLE_MIX):
        """Publish a TtsRequest."""
        message = TtsRequest()
        message.text = text
        message.provider = TtsProvider(name=provider_name, voice=voice)
        message.handle = handle
        self.requests.publish(message)

    def test_speech_arrives_as_chunks(self, proc_output, node_under_test):
        """The tone engine's speech arrives whole, at its own rate, with the request's handle."""
        self.wait_for_node()
        words = 3
        self.request('one two three', 'tone', voice='880', handle=StreamHeader.HANDLE_QUEUE)

        deadline = time.time() + 15.0
        while time.time() < deadline and not any(
                chunk.stream.sequence == StreamHeader.SEQUENCE_EOS for chunk in self.chunks):
            rclpy.spin_once(self.test_node, timeout_sec=0.1)
        proc_output.assertWaitFor('Sent <tts request with text one two three...>',
                                  process=node_under_test, timeout=10)

        self.assertTrue(self.chunks, 'no chunks arrived')
        self.assertEqual(self.chunks[-1].stream.sequence, StreamHeader.SEQUENCE_EOS)
        audio = self.chunks[:-1]
        self.assertTrue(audio, 'only the end of the stream arrived')
        uuids = {bytes(chunk.stream.uuid.uuid) for chunk in self.chunks}
        self.assertEqual(len(uuids), 1, 'the chunks should belong to one stream')
        self.assertEqual([chunk.stream.sequence for chunk in audio],
                         list(range(1, len(audio) + 1)))
        for chunk in audio:
            self.assertEqual(chunk.stream.sample_rate, TONE_SAMPLERATE)
            self.assertEqual(chunk.stream.channels, 1)
            self.assertEqual(chunk.stream.encoding, StreamHeader.ENCODING_PCM_S16LE)
            self.assertEqual(chunk.stream.handle, StreamHeader.HANDLE_QUEUE)
            self.assertEqual(chunk.header.frame_id, FRAME_ID)
        # The last chunk may be filled out to a whole chunk
        frames = sum(len(chunk.data) // 2 for chunk in audio)
        self.assertGreaterEqual(frames, words * TONE_WORD_FRAMES)
        self.assertLess(frames, words * TONE_WORD_FRAMES + FRAMES)

    def test_unknown_provider_is_rejected(self, proc_output, node_under_test):
        """A request for a provider that is not installed is logged, and sends nothing."""
        self.wait_for_node()
        self.request('no such engine', 'no_such_provider')
        proc_output.assertWaitFor('Unsupported TTS provider no_such_provider',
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
