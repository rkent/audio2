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

"""Launch file for audio2_play_node integration tests."""

import array
import contextlib
import http.server
import io
import json
import math
import os
from pathlib import Path
import re
import struct
import sys
import tempfile
import threading
import time
import unittest
import wave

from audio2_stream_msgs.msg import AudioChunk, StreamHeader, TtsProvider, TtsRequest

import domain_coordinator

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.node import Node

from unique_identifier_msgs.msg import UUID


# A ROS domain of the test's own, reserved until the test process exits. In the shared domain,
# another audio2_play_node (such as one a developer is running) would also receive the test's
# requests and send its own to the fake server, and would satisfy the wait for a subscriber
# before the node under test had one. The environment's ROS_DOMAIN_ID is deliberately ignored.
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


# The port in the installed voca-http template, which the fake server stands in for
TEMPLATE_PORT = 5004


class FakeTtsServer:
    """
    HTTP server on the voca-http template's port that answers every POST the same way.

    Records each request body, parsed as JSON, in requests and sets received.
    """

    def __init__(self, status, body):
        server = self

        class Handler(http.server.BaseHTTPRequestHandler):

            def do_POST(self):
                length = int(self.headers.get('Content-Length', 0))
                server.requests.append(json.loads(self.rfile.read(length)))
                self.send_response(status)
                self.send_header('Content-Type', 'audio/wav')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                server.received.set()

            def log_message(self, *args):
                pass

        self.requests = []
        self.received = threading.Event()
        # Raises OSError if the port is in use, for example by a real voca_tts_server
        self.httpd = http.server.ThreadingHTTPServer(('127.0.0.1', TEMPLATE_PORT), Handler)
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join()


# Provider name of the fake worker registered for the node under test
FAKE_WORKER = 'fake-worker'


def make_worker_prefix():
    """
    Return an install prefix that registers test/integration/fake_tts_worker.py as a worker.

    The node finds it through AMENT_PREFIX_PATH, so the test worker is never installed.
    """
    prefix = Path(tempfile.mkdtemp(prefix='audio2_worker_prefix_'))
    index = prefix / 'share' / 'ament_index' / 'resource_index' / 'audio2_stream_tts_workers'
    index.mkdir(parents=True)
    worker = Path(__file__).resolve().parent.parent / 'fake_tts_worker.py'
    (index / FAKE_WORKER).write_text(
        json.dumps({'executable': sys.executable, 'args': [str(worker)]}))
    return str(prefix)


def generate_test_description():
    """
    Generate the launch description for the integration test.

    Launches audio2_play_node with a null ALSA device to avoid hardware
    dependencies.
    """
    # Launch the node under test with null ALSA device
    node_under_test = LaunchNode(
        package='audio2_stream',
        executable='audio2_play_node',
        name='audio2_play_node_test',
        parameters=[{
            'device_name': 'null',  # ALSA null device; on Windows no such device exists
            'stream_queue_frames': 480
        }],
        additional_env={'AMENT_PREFIX_PATH': make_worker_prefix() + os.pathsep +
                        os.environ.get('AMENT_PREFIX_PATH', ''),
                        'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV},
        output='screen',
        emulate_tty=True,
    )

    return launch.LaunchDescription([
        node_under_test,
        # Tells launch when to start the tests
        ReadyToTest()
    ]), {'node_under_test': node_under_test}


class TestAudio2PlayNodeBasic(unittest.TestCase):
    """Basic integration tests for audio2_play_node in the launch file."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 for testing, in the node under test's domain."""
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Shutdown ROS 2 after all tests."""
        rclpy.shutdown()

    def setUp(self):
        """Create test node for each test."""
        self.test_node = Node('test_audio2_play_basic')

    def tearDown(self):
        """Clean up test node."""
        self.test_node.destroy_node()

    def test_node_exists(self):
        """Test that the audio2_play_node is discoverable."""
        import time
        # Wait for discovery to find it, which can take several seconds on a slow machine
        deadline = time.monotonic() + 10.0
        node_names = self.test_node.get_node_names()
        while 'audio2_play_node_test' not in node_names and time.monotonic() < deadline:
            time.sleep(0.1)
            node_names = self.test_node.get_node_names()
        self.assertIn('audio2_play_node_test', node_names,
                      'audio2_play_node should be running')

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_chunk_stream_opens_device_in_its_format(self, proc_output, node_under_test):
        """Test that a stream of audio chunks opens the device at the chunks' rate and channels."""
        publisher = self.test_node.create_publisher(AudioChunk, 'audio_stream_chunks', 10)
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           'audio2_play_node should subscribe to audio_stream_chunks')

        # Neither format is the device's preferred 24000 Hz mono
        for samplerate, channels in ((48000, 2), (16000, 1)):
            uuid = UUID(uuid=list(os.urandom(16)))
            for sequence in range(5):
                message = AudioChunk()
                message.header.uuid = uuid
                message.header.sequence = sequence
                message.data = array.array('B', make_wav_chunk(samplerate, channels, 480))
                publisher.publish(message)
                time.sleep(0.01)
            end_of_stream = AudioChunk()
            end_of_stream.header.uuid = uuid
            end_of_stream.header.sequence = StreamHeader.SEQUENCE_EOS
            publisher.publish(end_of_stream)

            proc_output.assertWaitFor(
                re.compile(f'Opening audio device null for playback of <.*>: '
                           f'channels={channels}, samplerate={samplerate},'),
                process=node_under_test, timeout=10)

    def publish_tts(self, name, text, voice=''):
        """Publish a TtsRequest once audio2_play_node subscribes to tts_request."""
        publisher = self.test_node.create_publisher(TtsRequest, 'tts_request', 10)
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           'audio2_play_node should subscribe to tts_request')
        message = TtsRequest()
        message.provider = TtsProvider(name=name, voice=voice)
        message.text = text
        publisher.publish(message)

    def start_fake_server(self, status, body):
        """Start a FakeTtsServer, skipping the test if its port is in use."""
        try:
            server = FakeTtsServer(status, body)
        except OSError as error:
            self.skipTest(f'port {TEMPLATE_PORT} unavailable: {error}')
        self.addCleanup(server.close)
        return server

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_tts_template_sends_request_and_plays(self, proc_output, node_under_test):
        """Test that a template provider posts the escaped request and plays the reply."""
        server = self.start_fake_server(200, make_wav_chunk(32000, 2, 3200))
        # Characters that would break the template's JSON if they were not escaped
        text = 'Say "hi" \\ then\nstop'
        self.publish_tts('voca-http', text, voice='alloy')

        self.assertTrue(server.received.wait(10), 'the template request should reach the server')
        self.assertEqual(server.requests, [{'text': text, 'voice': 'alloy'}])
        # 32000 Hz stereo, a format no other test uses
        # The stream's description includes the text, whose newline splits the line
        proc_output.assertWaitFor('>: channels=2, samplerate=32000,',
                                  process=node_under_test, timeout=10)

    def test_tts_template_http_error_reported(self, proc_output, node_under_test):
        """Test that an HTTP error from a template provider is reported."""
        server = self.start_fake_server(500, b'')
        self.publish_tts('voca-http', 'Server error test')
        self.assertTrue(server.received.wait(10), 'the template request should reach the server')
        proc_output.assertWaitFor('HTTP error code: 500', process=node_under_test, timeout=10)

    def test_tts_unknown_provider_reported(self, proc_output, node_under_test):
        """Test that a provider with no engine or template is reported."""
        self.publish_tts('no-such-provider', 'Unknown provider test')
        proc_output.assertWaitFor('Unsupported TTS provider no-such-provider',
                                  process=node_under_test, timeout=10)

    def test_tts_invalid_provider_name_rejected(self, proc_output, node_under_test):
        """Test that a provider name that could reach outside the template folder is rejected."""
        self.publish_tts('../tts/openai', 'Invalid name test')
        proc_output.assertWaitFor('Invalid TTS provider name: ../tts/openai',
                                  process=node_under_test, timeout=10)

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_tts_engine_plugin_plays(self, proc_output, node_under_test):
        """Test that a provider implemented by an engine plugin (the built-in tone) plays."""
        self.publish_tts('tone', 'beep beep')
        # The tone engine plays 8000 Hz mono, a format no other test uses
        proc_output.assertWaitFor(
            'Opening audio device null for playback of <tts request with text beep beep...>: '
            'channels=1, samplerate=8000,',
            process=node_under_test, timeout=10)

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_tts_worker_plays(self, proc_output, node_under_test):
        """Test that a provider implemented by a registered worker program plays."""
        self.publish_tts(FAKE_WORKER, 'three short words', voice='stereo')
        # The fake worker's stereo voice is 16000 Hz stereo, a format no other test uses
        proc_output.assertWaitFor(
            'Opening audio device null for playback of '
            '<tts request with text three short words...>: channels=2, samplerate=16000,',
            process=node_under_test, timeout=30)

    def test_tts_empty_text_rejected(self, proc_output, node_under_test):
        """Test that a request with no text is rejected."""
        self.publish_tts('tone', '')
        proc_output.assertWaitFor('TTS text cannot be empty', process=node_under_test,
                                  timeout=10)


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):
    """Test that the node exits cleanly after shutdown."""

    def test_exit_code(self, proc_info, node_under_test):
        """Verify that the node exits with code 0 or SIGINT."""
        from launch_testing.asserts import assertExitCodes
        # Accept both 0 (clean exit) and -2 (SIGINT) as valid
        allowed = [0, -2]
        if sys.platform == 'win32':
            # Windows cannot deliver SIGINT, so launch terminates the process with exit code 1
            allowed.append(1)
        assertExitCodes(proc_info, allowed, process=node_under_test)
