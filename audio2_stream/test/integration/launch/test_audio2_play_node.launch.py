"""Launch file for audio2_play_node integration tests."""

import array
import http.server
import io
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import threading
import time
import unittest
import wave

from audio2_stream_msgs.msg import AudioChunk, StreamHeader, TtsProvider, TtsRequest

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.node import Node

from unique_identifier_msgs.msg import UUID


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


# The port in the installed tiny-tts-http template, which the fake server stands in for
TEMPLATE_PORT = 5001


class FakeTtsServer:
    """
    HTTP server on the tiny-tts-http template's port that answers every POST the same way.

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
        # Raises OSError if the port is in use, for example by a real tiny_tts_server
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
            'sample_format': 14,  # SampleFormat::Float
            'stream_queue_frames': 480
        }],
        additional_env={'AMENT_PREFIX_PATH': make_worker_prefix() + os.pathsep +
                        os.environ.get('AMENT_PREFIX_PATH', '')},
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
        """Initialize ROS 2 for testing."""
        rclpy.init()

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
        # Give node time to initialize
        time.sleep(2.0)

        # Check that node exists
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

            # Printed by the node's library to stdout; assertWaitFor reads stderr by default
            proc_output.assertWaitFor(
                f'DeviceTerminal::open called with params: device=null, '
                f'channels={channels}, samplerate={samplerate}',
                process=node_under_test, timeout=10, stream='stdout')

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
    @unittest.skipUnless(shutil.which('espeak-ng') or shutil.which('espeak'),
                         'espeak is not installed')
    def test_tts_espeak_plays(self, proc_output, node_under_test):
        """Test that an espeak request plays at espeak's format and the source finishes."""
        self.publish_tts('espeak', 'Testing espeak')
        # espeak writes 22050 Hz mono, a format no other test uses
        proc_output.assertWaitFor(
            'DeviceTerminal::open called with params: device=null, channels=1, samplerate=22050',
            process=node_under_test, timeout=10, stream='stdout')
        # The node destroys the stream once it has finished playing
        proc_output.assertWaitFor('called for tts request with text Testing espeak...',
                                  process=node_under_test, timeout=15, stream='stdout')

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_tts_template_sends_request_and_plays(self, proc_output, node_under_test):
        """Test that a template provider posts the escaped request and plays the reply."""
        server = self.start_fake_server(200, make_wav_chunk(32000, 2, 3200))
        # Characters that would break the template's JSON if they were not escaped
        text = 'Say "hi" \\ then\nstop'
        self.publish_tts('tiny-tts-http', text, voice='alloy')

        self.assertTrue(server.received.wait(10), 'the template request should reach the server')
        self.assertEqual(server.requests, [{'text': text, 'voice': 'alloy'}])
        # 32000 Hz stereo, a format no other test uses
        proc_output.assertWaitFor(
            'DeviceTerminal::open called with params: device=null, channels=2, samplerate=32000',
            process=node_under_test, timeout=10, stream='stdout')

    def test_tts_template_http_error_reported(self, proc_output, node_under_test):
        """Test that an HTTP error from a template provider is reported."""
        server = self.start_fake_server(500, b'')
        self.publish_tts('tiny-tts-http', 'Server error test')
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
            'DeviceTerminal::open called with params: device=null, channels=1, samplerate=8000',
            process=node_under_test, timeout=10, stream='stdout')
        proc_output.assertWaitFor('called for tts request with text beep beep...',
                                  process=node_under_test, timeout=10, stream='stdout')

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_tts_worker_plays(self, proc_output, node_under_test):
        """Test that a provider implemented by a registered worker program plays."""
        self.publish_tts(FAKE_WORKER, 'three short words', voice='stereo')
        # The fake worker's stereo voice is 16000 Hz stereo, a format no other test uses
        proc_output.assertWaitFor(
            'DeviceTerminal::open called with params: device=null, channels=2, samplerate=16000',
            process=node_under_test, timeout=30, stream='stdout')
        proc_output.assertWaitFor('called for tts request with text three short words...',
                                  process=node_under_test, timeout=10, stream='stdout')

    def test_tts_empty_text_rejected(self, proc_output, node_under_test):
        """Test that a request with no text is rejected."""
        self.publish_tts('espeak', '')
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
