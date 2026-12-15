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

from action_msgs.msg import GoalStatus

from audio2_stream_msgs.action import Play, Say
from audio2_stream_msgs.msg import AudioChunk, StreamHeader, TtsProvider, TtsRequest

import domain_coordinator

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.action import ActionClient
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


def sine_frames(samplerate, frames):
    """Return a 440 Hz sine at a quarter of full scale, one value per frame."""
    return [0.25 * math.sin(2 * math.pi * 440 * frame / samplerate) for frame in range(frames)]


def make_pcm_s16_chunk(samplerate, channels, frames):
    """Return a sine wave as an AudioChunk's data in ENCODING_PCM_S16LE."""
    return b''.join(struct.pack('<h', int(value * 32767)) * channels
                    for value in sine_frames(samplerate, frames))


def make_pcm_f32_chunk(samplerate, channels, frames):
    """Return a sine wave as an AudioChunk's data in ENCODING_PCM_F32LE."""
    return b''.join(struct.pack('<f', value) * channels
                    for value in sine_frames(samplerate, frames))


def make_wav_chunk(samplerate, channels, frames):
    """Return a 16-bit PCM WAV file of a sine wave, as an AudioChunk's data in ENCODING_SNDFILE."""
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


# Sound files for the play action: 1 s and 0.5 s of 48000 Hz stereo
FIXTURES = Path(__file__).resolve().parent.parent / 'test_fixtures'
LONG_FILE = str(FIXTURES / 'test_audio.wav')
SHORT_FILE = str(FIXTURES / 'test_audio_short.wav')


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

        # One stream in each encoding. No format is the device's preferred 24000 Hz mono.
        cases = (
            ('s16', StreamHeader.ENCODING_PCM_S16LE, 48000, 2),
            ('f32', StreamHeader.ENCODING_PCM_F32LE, 16000, 1),
            ('wav', StreamHeader.ENCODING_SNDFILE, 22050, 1),
        )
        for name, encoding, samplerate, channels in cases:
            if encoding == StreamHeader.ENCODING_PCM_S16LE:
                data = make_pcm_s16_chunk(samplerate, channels, 480)
            elif encoding == StreamHeader.ENCODING_PCM_F32LE:
                data = make_pcm_f32_chunk(samplerate, channels, 480)
            else:
                data = make_wav_chunk(samplerate, channels, 480)
            uuid = UUID(uuid=list(os.urandom(16)))
            for sequence in range(5):
                message = AudioChunk()
                message.stream.uuid = uuid
                message.stream.sequence = sequence
                message.stream.description = f'chunk test {name}'
                message.stream.encoding = encoding
                message.stream.sample_rate = samplerate
                message.stream.channels = channels
                message.data = array.array('B', data)
                publisher.publish(message)
                time.sleep(0.01)
            end_of_stream = AudioChunk()
            end_of_stream.stream.uuid = uuid
            end_of_stream.stream.sequence = StreamHeader.SEQUENCE_EOS
            publisher.publish(end_of_stream)

            proc_output.assertWaitFor(
                re.compile(f'Opening audio device null for playback of '
                           f'<Stream for topic callback: chunk test {name}>: '
                           f'channels={channels}, samplerate={samplerate},'),
                process=node_under_test, timeout=10)

    def test_chunk_without_format_reported(self, proc_output, node_under_test):
        """Test that a raw chunk whose header gives no format is reported, not played."""
        publisher = self.test_node.create_publisher(AudioChunk, 'audio_stream_chunks', 10)
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        message = AudioChunk()
        message.stream.uuid = UUID(uuid=list(os.urandom(16)))
        message.stream.sequence = 1
        message.stream.description = 'formatless chunk'
        message.data = array.array('B', make_pcm_s16_chunk(48000, 1, 480))
        publisher.publish(message)
        proc_output.assertWaitFor(
            "Cannot play audio chunk 1 of <formatless chunk>: the chunk's header gives no "
            'sample rate or channel count',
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

    def action_client(self, action_type, name):
        """Return a client of one of the node's actions, once its server is found."""
        client = ActionClient(self.test_node, action_type, name)
        self.addCleanup(client.destroy)
        self.assertTrue(client.wait_for_server(timeout_sec=10.0),
                        f'audio2_play_node should serve the {name} action')
        return client

    def spin_until(self, done, timeout=10.0):
        """Spin the test node until done() is true, or timeout. Return done()."""
        deadline = time.monotonic() + timeout
        while not done() and time.monotonic() < deadline:
            rclpy.spin_once(self.test_node, timeout_sec=0.05)
        return done()

    def send_goal(self, client, goal):
        """Send a goal, and return its handle and the list its feedback states are added to."""
        states = []
        future = client.send_goal_async(
            goal, feedback_callback=lambda message: states.append(message.feedback.state))
        self.assertTrue(self.spin_until(future.done), 'the goal should be answered')
        handle = future.result()
        self.assertTrue(handle.accepted, 'the goal should be accepted')
        return handle, states

    def wait_result(self, handle, timeout=20.0):
        """Wait for a goal to end, and return its action status and result."""
        future = handle.get_result_async()
        self.assertTrue(self.spin_until(future.done, timeout), 'the goal should end')
        return future.result().status, future.result().result

    def play_loop(self):
        """Start playing the long file in a loop, and return its goal handle once it plays."""
        client = self.action_client(Play, 'play')
        handle, states = self.send_goal(client, Play.Goal(path=LONG_FILE, loop=True))
        self.assertTrue(self.spin_until(lambda: Play.Feedback.PLAYING in states),
                        'the loop should start playing')
        return handle

    def cancel(self, handle):
        """Cancel a goal and check that it ends as cancelled."""
        future = handle.cancel_goal_async()
        self.assertTrue(self.spin_until(future.done), 'the cancel request should be answered')
        status, result = self.wait_result(handle)
        self.assertEqual(status, GoalStatus.STATUS_CANCELED)
        self.assertEqual(result.status, Play.Result.CANCELED, result.message)

    @unittest.skipIf(sys.platform != 'linux', 'needs the ALSA null device to play')
    def test_say_action_reports_done(self):
        """Test that a say goal succeeds once its speech has played."""
        client = self.action_client(Say, 'say')
        handle, states = self.send_goal(
            client, Say.Goal(provider=TtsProvider(name='tone'), text='say action test'))
        status, result = self.wait_result(handle)
        self.assertEqual(result.status, Say.Result.DONE, result.message)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.assertIn(Say.Feedback.PLAYING, states)

    def test_say_action_bad_request_fails(self):
        """Test that a say goal for a provider that does not exist fails, saying why."""
        client = self.action_client(Say, 'say')
        handle, _ = self.send_goal(
            client, Say.Goal(provider=TtsProvider(name='no-such-provider'), text='hello'))
        status, result = self.wait_result(handle)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.status, Say.Result.FAILED)
        self.assertEqual(result.message, 'Unsupported TTS provider no-such-provider')

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_say_action_engine_error_fails(self):
        """Test that a say goal whose engine fails ends with the engine's error."""
        client = self.action_client(Say, 'say')
        # The tone engine's voice is a frequency
        handle, _ = self.send_goal(
            client, Say.Goal(provider=TtsProvider(name='tone', voice='loud'), text='hello'))
        status, result = self.wait_result(handle)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.status, Say.Result.FAILED)
        self.assertIn('voice must be a frequency', result.message)

    @unittest.skipIf(sys.platform == 'win32', 'needs the ALSA null device')
    def test_play_action_missing_file_fails(self):
        """Test that a play goal for a file that cannot be opened fails, saying why."""
        client = self.action_client(Play, 'play')
        handle, _ = self.send_goal(client, Play.Goal(path='/nonexistent/sound.wav'))
        status, result = self.wait_result(handle)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.status, Play.Result.FAILED)
        self.assertIn('Cannot open file </nonexistent/sound.wav>', result.message)

    @unittest.skipIf(sys.platform != 'linux', 'needs the ALSA null device to play')
    def test_play_action_cancel_stops_loop(self):
        """Test that cancelling a looping play goal stops it, ending the goal as cancelled."""
        self.cancel(self.play_loop())

    @unittest.skipIf(sys.platform != 'linux', 'needs the ALSA null device to play')
    def test_play_action_handles_report_stopped_and_ignored(self):
        """Test the results of goals ignored (HANDLE_IGNORE) and cancelled (HANDLE_CANCEL)."""
        loop = self.play_loop()
        client = self.action_client(Play, 'play')

        ignored, _ = self.send_goal(
            client, Play.Goal(path=SHORT_FILE, handle=StreamHeader.HANDLE_IGNORE))
        status, result = self.wait_result(ignored)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.status, Play.Result.IGNORED, result.message)

        cancelling, _ = self.send_goal(
            client, Play.Goal(path=SHORT_FILE, handle=StreamHeader.HANDLE_CANCEL))
        status, result = self.wait_result(loop)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.status, Play.Result.STOPPED, result.message)
        self.assertIn('HANDLE_CANCEL', result.message)
        status, result = self.wait_result(cancelling)
        self.assertEqual(result.status, Play.Result.DONE, result.message)

    @unittest.skipIf(sys.platform != 'linux', 'needs the ALSA null device to play')
    def test_play_action_queued_goal_reports_queued_then_playing(self):
        """Test that a queued goal reports QUEUED, then PLAYING once the streams before it end."""
        loop = self.play_loop()
        client = self.action_client(Play, 'play')
        queued, states = self.send_goal(
            client, Play.Goal(path=SHORT_FILE, handle=StreamHeader.HANDLE_QUEUE))
        self.assertTrue(self.spin_until(lambda: Play.Feedback.QUEUED in states),
                        'the goal should report that it is queued')
        self.assertNotIn(Play.Feedback.PLAYING, states)

        self.cancel(loop)
        status, result = self.wait_result(queued)
        self.assertEqual(result.status, Play.Result.DONE, result.message)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(states, [Play.Feedback.QUEUED, Play.Feedback.PLAYING])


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
