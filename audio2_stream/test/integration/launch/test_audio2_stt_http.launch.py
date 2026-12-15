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

"""Launch test for audio2_stt_node with an HTTP template provider, against a stand-in server."""

# The provider is the installed template whisper_server, for whisper.cpp's server at
# 127.0.0.1:8080. The test serves that port itself, and is skipped if it is in use.

import array
import contextlib
import http.server
import json
import math
import os
import struct
import sys
import threading
import time
import unittest

from audio2_stream_msgs.msg import AudioChunk, StreamHeader, SttResult

import domain_coordinator

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters

import rclpy
from rclpy.node import Node

from unique_identifier_msgs.msg import UUID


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

AUDIO_TOPIC = 'stt_http_test_chunks'
PROVIDER = 'whisper_server'
SERVER_ADDRESS = ('127.0.0.1', 8080)
NODE_NAME = 'audio2_stt_http_test'
FIRST_PROMPT = 'Kent and Rosie.'
# Quotes and a backslash, which the template must escape
SECOND_PROMPT = 'Say "goodbye" \\ wave.'
SAMPLERATE = 48000
FRAMES = 480  # 10 ms


class _Handler(http.server.BaseHTTPRequestHandler):
    """Answers each POST with the next of the server's replies, and records the request."""

    def do_POST(self):  # noqa: N802 (the name http.server calls)
        length = int(self.headers.get('Content-Length', 0))
        body = self.rfile.read(length)
        server = self.server
        server.requests.append((self.path, self.headers.get('Content-Type', ''), body))
        text = server.replies[min(len(server.requests), len(server.replies)) - 1]
        # As whisper-server's verbose_json: the text in segments, with the language
        reply = json.dumps({
            'task': 'transcribe', 'language': 'en', 'text': text,
            'segments': [{'id': 0, 'text': text, 'avg_logprob': -0.1, 'no_speech_prob': 0.01}],
        }).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(reply)))
        self.end_headers()
        self.wfile.write(reply)

    def log_message(self, *args):
        """Keep the test's output quiet."""


def _start_server():
    """Serve SERVER_ADDRESS on a thread; None if the port is in use."""
    try:
        server = http.server.ThreadingHTTPServer(SERVER_ADDRESS, _Handler)
    except OSError:
        return None
    server.requests = []
    server.replies = [' Hello, robot. ', 'Goodbye.']
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def make_pcm_chunk(amplitude):
    """Return 10 ms of a 440 Hz sine, mono, as an AudioChunk's data in ENCODING_PCM_S16LE."""
    samples = [int(amplitude * 32767 * math.sin(2 * math.pi * 440 * frame / SAMPLERATE))
               for frame in range(FRAMES)]
    return struct.pack(f'<{FRAMES}h', *samples)


def generate_test_description():
    """Launch audio2_stt_node with the whisper_server template provider."""
    node_under_test = LaunchNode(
        package='audio2_stream',
        executable='audio2_stt_node',
        name=NODE_NAME,
        parameters=[{
            'audio_topic': AUDIO_TOPIC,
            'stt_default_provider': PROVIDER,
            'stt_prompt': FIRST_PROMPT,
            # The test waits for the first result in the middle of the stream
            'idle_timeout': 10.0,
            # The built-in detector: Silero, if installed, may need to download its model
            f'{PROVIDER}.vad': 'energy',
        }],
        additional_env={'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV},
        output='screen',
        emulate_tty=True,
    )
    return launch.LaunchDescription([node_under_test, ReadyToTest()]), {
        'node_under_test': node_under_test}


class TestAudio2SttHttp(unittest.TestCase):
    """Each utterance in a stream is sent to the server, and its text published."""

    @classmethod
    def setUpClass(cls):
        """Start the stand-in server, and initialize ROS 2 in the node's domain."""
        cls.server = _start_server()
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Stop the server, and shut down ROS 2."""
        if cls.server:
            cls.server.shutdown()
            cls.server.server_close()
        rclpy.shutdown()

    def setUp(self):
        """Create a node to publish from and receive results with."""
        if self.server is None:
            self.skipTest(f'port {SERVER_ADDRESS[1]} is in use')
        self.test_node = Node('test_audio2_stt_http')
        self.results = []
        self.test_node.create_subscription(SttResult, 'stt_result', self.results.append, 10)

    def tearDown(self):
        """Destroy the test node."""
        self.test_node.destroy_node()

    def set_prompt(self, prompt):
        """Set the node's stt_prompt parameter, as ros2 param set does."""
        client = self.test_node.create_client(SetParameters, f'/{NODE_NAME}/set_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        request = SetParameters.Request()
        request.parameters = [Parameter(name='stt_prompt', value=ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=prompt))]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.test_node, future, timeout_sec=10.0)
        self.assertIsNotNone(future.result())
        self.assertTrue(future.result().results[0].successful)
        self.test_node.destroy_client(client)

    def test_utterances_are_sent(self, proc_output, node_under_test):
        """
        Two utterances give two requests, and two final results with the server's text.

        The prompt is changed between them: each request has the prompt of its time.
        """
        publisher = self.test_node.create_publisher(AudioChunk, AUDIO_TOPIC, 100)
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           f'audio2_stt_node should subscribe to {AUDIO_TOPIC}')

        uuid = UUID(uuid=list(os.urandom(16)))
        silence = array.array('B', make_pcm_chunk(0.0))
        tone = array.array('B', make_pcm_chunk(0.3))
        sequence = 0

        def send(chunks):
            nonlocal sequence
            for data in chunks:
                sequence += 1
                message = AudioChunk()
                message.stream.uuid = uuid
                message.stream.sequence = sequence
                message.stream.description = 'http test'
                message.stream.encoding = StreamHeader.ENCODING_PCM_S16LE
                message.stream.sample_rate = SAMPLERATE
                message.stream.channels = 1
                message.header.stamp.sec = 1000
                message.header.frame_id = 'mic_link'
                message.data = data
                publisher.publish(message)
                time.sleep(0.002)

        # 0.3 s silence, 0.8 s tone, then silence until the first result
        send([silence] * 30 + [tone] * 80 + [silence] * 60)
        deadline = time.time() + 15.0
        while not self.results and time.time() < deadline:
            send([silence] * 5)
            rclpy.spin_once(self.test_node, timeout_sec=0.01)
        self.assertEqual(len(self.results), 1, 'the first utterance should be transcribed')
        self.set_prompt(SECOND_PROMPT)
        # 0.5 s tone, 0.3 s silence
        send([tone] * 50 + [silence] * 30)
        end_of_stream = AudioChunk()
        end_of_stream.stream.uuid = uuid
        end_of_stream.stream.sequence = StreamHeader.SEQUENCE_EOS
        publisher.publish(end_of_stream)

        deadline = time.time() + 15.0
        while len(self.results) < 2 and time.time() < deadline:
            rclpy.spin_once(self.test_node, timeout_sec=0.1)
        self.assertEqual([r.text for r in self.results], ['Hello, robot.', 'Goodbye.'])
        for result in self.results:
            self.assertTrue(result.is_final)
            self.assertEqual(result.provider, PROVIDER)
            self.assertEqual(result.language, 'en')
            self.assertAlmostEqual(result.confidence, math.exp(-0.1), places=4)
            self.assertEqual(list(result.stream_uuid.uuid), list(uuid.uuid))
            self.assertEqual(result.header.frame_id, 'mic_link', "the stream's frame")
        first = self.results[0]
        start = first.header.stamp.sec + first.header.stamp.nanosec * 1e-9
        # The speech starts at 0.3 s; the request includes 0.2 s of padding before it
        self.assertAlmostEqual(start, 1000.1, delta=0.05)

        self.assertEqual(len(self.server.requests), 2)
        path, content_type, body = self.server.requests[0]
        self.assertEqual(path, '/inference')
        self.assertTrue(content_type.startswith('multipart/form-data'), content_type)
        self.assertIn(b'name="response_format"\r\n\r\nverbose_json', body)
        self.assertIn(b'filename="speech.wav"', body)
        self.assertIn(b'RIFF', body)
        self.assertNotIn(b'name="language"', body, 'an empty language is left out')
        self.assertIn(b'name="prompt"\r\n\r\n' + FIRST_PROMPT.encode() + b'\r\n', body)
        body = self.server.requests[1][2]
        self.assertIn(b'name="prompt"\r\n\r\n' + SECOND_PROMPT.encode() + b'\r\n', body)
        proc_output.assertWaitFor('Finished transcribing <http test>', process=node_under_test,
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
