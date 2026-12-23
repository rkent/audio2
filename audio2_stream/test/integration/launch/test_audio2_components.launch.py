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

"""Integration test of the audio2_stream nodes as components in one container."""

import contextlib
import os
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest

from audio2_stream_msgs.msg import PlayFile, TtsProvider, TtsRequest

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

import domain_coordinator

import launch

from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.node import Node


# A ROS domain of the test's own, as in test_audio2_play_node.launch.py. Launch loads the
# components into the container with service calls from its own node, so that node must be in
# the domain too: set for this process, before launch starts it.
_domain_reservation = contextlib.ExitStack()
DOMAIN_ID = _domain_reservation.enter_context(domain_coordinator.domain_id())
os.environ['ROS_DOMAIN_ID'] = str(DOMAIN_ID)

# Find only this computer's nodes, as in test_audio2_play_node.launch.py
LOCALHOST_ENV = ({'ROS_LOCALHOST_ONLY': '1'} if os.environ.get('ROS_DISTRO') == 'humble'
                 else {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'})
os.environ.update(LOCALHOST_ENV)

# Where the record component writes the stream the play-remote component sends it
RECORD_DIR = Path(tempfile.mkdtemp(prefix='audio2_components_test_'))
RECORD_PATH = RECORD_DIR / 'component.wav'
STREAM_TOPIC = 'component_chunks'
# The same stream between a second play-remote and record pair, by the memory transport
MEMORY_RECORD_PATH = RECORD_DIR / 'component_memory.wav'
MEMORY_ENDPOINT = 'memory_chunks'
# Speech from the tts component, by the memory transport, recorded by a third record component
TTS_RECORD_PATH = RECORD_DIR / 'component_tts.wav'
TTS_ENDPOINT = 'tts_memory_chunks'
# The tone engine's audio (src/plugins/ToneEngine.cpp): 8000 Hz mono, 0.2 s for each word
TONE_SAMPLERATE = 8000
TONE_WORD_FRAMES = 1600
FRAMES = 480
# 0.5 s of 48000 Hz stereo
SHORT_FILE = str(Path(__file__).resolve().parent.parent / 'test_fixtures' / 'test_audio_short.wav')

NODE_NAMES = ['audio2_play_node', 'audio2_capture_node', 'audio2_play_remote_node',
              'audio2_record_node', 'audio2_stt_node', 'audio2_tts_node']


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
    """Launch a container with every audio2_stream component, using intra-process comms."""
    intra_process = [{'use_intra_process_comms': True}]

    def component(plugin, name, parameters, remappings=None):
        return ComposableNode(package='audio2_stream', plugin=plugin, name=name,
                              parameters=[parameters], remappings=remappings or [],
                              extra_arguments=intra_process)

    container = ComposableNodeContainer(
        name='audio2_test_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            # The ALSA null device; on Windows no such device exists, and the node only warns
            component('audio2_stream::PlayNode', 'audio2_play_node', {'device_name': 'null'}),
            # Not capturing, so that no audio device is needed
            component('audio2_stream::CaptureNode', 'audio2_capture_node',
                      {'auto_start': False}),
            # The stream between these two is best effort, their chunk_qos_reliability
            component('audio2_stream::PlayRemoteNode', 'audio2_play_remote_node',
                      {'chunk_qos_reliability': 'best_effort'}),
            component('audio2_stream::RecordNode', 'audio2_record_node', {
                'audio_topics': [STREAM_TOPIC],
                'file_pattern': str(RECORD_PATH),
                'chunk_qos_reliability': 'best_effort',
            }),
            component('audio2_stream::SttNode', 'audio2_stt_node',
                      {'stt_default_provider': 'level'}),
            # A pair that streams by the memory transport, within the container
            component('audio2_stream::PlayRemoteNode', 'audio2_play_remote_memory',
                      {'audio_transport': 'memory'},
                      remappings=[('play_file_remote', 'play_file_remote_memory')]),
            component('audio2_stream::RecordNode', 'audio2_record_memory', {
                'audio_topics': [MEMORY_ENDPOINT],
                'file_pattern': str(MEMORY_RECORD_PATH),
                'audio_transport': 'memory',
            }, remappings=[('record_file', 'record_file_memory')]),
            # Speech sent by the memory transport, and recorded
            component('audio2_stream::TtsNode', 'audio2_tts_node', {
                'audio_transport': 'memory',
                'tts_topic': TTS_ENDPOINT,
            }),
            component('audio2_stream::RecordNode', 'audio2_record_tts', {
                'audio_topics': [TTS_ENDPOINT],
                'file_pattern': str(TTS_RECORD_PATH),
                'audio_transport': 'memory',
            }, remappings=[('record_file', 'record_file_tts')]),
        ],
        additional_env={'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV},
        output='screen',
        emulate_tty=True,
    )
    return launch.LaunchDescription([container, ReadyToTest()]), {'container': container}


class TestAudio2Components(unittest.TestCase):
    """The nodes load as components, and stream audio to each other in the container."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 in the container's domain."""
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Shutdown ROS 2."""
        rclpy.shutdown()

    def setUp(self):
        """Create a node to look for the components and send requests from."""
        self.test_node = Node('test_audio2_components')

    def tearDown(self):
        """Destroy the test node."""
        self.test_node.destroy_node()

    def test_components_load(self):
        """Every component is loaded and found."""
        # Discovery can take several seconds on a slow machine
        deadline = time.monotonic() + 20.0
        missing = NODE_NAMES
        while missing and time.monotonic() < deadline:
            time.sleep(0.2)
            names = self.test_node.get_node_names()
            missing = [name for name in NODE_NAMES if name not in names]
        self.assertEqual(missing, [], 'every component should be loaded')

    def test_stream_between_components(self, proc_output, container):
        """A file streamed by the play-remote component is recorded whole by the record one."""
        publisher = self.test_node.create_publisher(PlayFile, 'play_file_remote', 10)
        deadline = time.time() + 20.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           'the play-remote component should subscribe to play_file_remote')
        # The record component subscribes to STREAM_TOPIC when it starts; wait for it
        proc_output.assertWaitFor(f'Recording topic {STREAM_TOPIC}', process=container,
                                  timeout=20)

        publisher.publish(PlayFile(path=SHORT_FILE, topic=STREAM_TOPIC))
        proc_output.assertWaitFor(f'Closed {RECORD_PATH}', process=container, timeout=20)
        self.assertEqual(wav_info(RECORD_PATH), (48000, 2, 24000))

    def test_stream_by_memory_transport(self, proc_output, container):
        """A file streamed by the memory transport is recorded whole, as by ROS messages."""
        publisher = self.test_node.create_publisher(PlayFile, 'play_file_remote_memory', 10)
        deadline = time.time() + 20.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           'the memory play-remote component should subscribe')
        proc_output.assertWaitFor(f'Recording topic {MEMORY_ENDPOINT}', process=container,
                                  timeout=20)

        publisher.publish(PlayFile(path=SHORT_FILE, topic=MEMORY_ENDPOINT))
        proc_output.assertWaitFor(f'Closed {MEMORY_RECORD_PATH}', process=container, timeout=20)
        self.assertEqual(wav_info(MEMORY_RECORD_PATH), (48000, 2, 24000))

    def test_speech_by_memory_transport(self, proc_output, container):
        """The tts component's speech is recorded whole, at the engine's own rate."""
        publisher = self.test_node.create_publisher(TtsRequest, 'tts_request_remote', 10)
        deadline = time.time() + 20.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0,
                           'the tts component should subscribe to tts_request_remote')
        proc_output.assertWaitFor(f'Recording topic {TTS_ENDPOINT}', process=container,
                                  timeout=20)

        publisher.publish(TtsRequest(text='one two', provider=TtsProvider(name='tone')))
        proc_output.assertWaitFor(f'Closed {TTS_RECORD_PATH}', process=container, timeout=20)
        samplerate, channels, frames = wav_info(TTS_RECORD_PATH)
        self.assertEqual((samplerate, channels), (TONE_SAMPLERATE, 1))
        # The last chunk may be filled out to a whole chunk
        self.assertGreaterEqual(frames, 2 * TONE_WORD_FRAMES)
        self.assertLess(frames, 2 * TONE_WORD_FRAMES + FRAMES)

    def test_diagnostics(self):
        """Each component publishes its status on /diagnostics."""
        statuses = {}

        def receive(array):
            for status in array.status:
                statuses[status.name] = status

        self.test_node.create_subscription(DiagnosticArray, '/diagnostics', receive, 10)
        expected = ['audio2_play_node: playback', 'audio2_capture_node: capture',
                    'audio2_play_remote_node: remote playback', 'audio2_record_node: recording',
                    'audio2_stt_node: speech to text', 'audio2_tts_node: text to speech']
        deadline = time.monotonic() + 20.0
        # The level engine is ready soon after the node starts
        while time.monotonic() < deadline and not (
                all(name in statuses for name in expected) and
                statuses['audio2_stt_node: speech to text'].message == 'Engine ready'):
            rclpy.spin_once(self.test_node, timeout_sec=0.1)
        self.assertEqual([name for name in expected if name not in statuses], [])

        def values(name):
            return {entry.key: entry.value for entry in statuses[name].values}

        capture = statuses['audio2_capture_node: capture']
        self.assertEqual((capture.level, capture.message), (DiagnosticStatus.OK, 'Not capturing'))
        stt = statuses['audio2_stt_node: speech to text']
        self.assertEqual((stt.level, stt.message), (DiagnosticStatus.OK, 'Engine ready'))
        self.assertEqual(values(stt.name)['provider'], 'level')
        self.assertEqual(values('audio2_record_node: recording')['topics'], STREAM_TOPIC)
        self.assertIn('streams_playing', values('audio2_play_node: playback'))
        self.assertEqual(values('audio2_tts_node: text to speech')['topic'], TTS_ENDPOINT)


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):
    """The container exits cleanly, unloading the components."""

    def test_exit_code(self, proc_info, container):
        """Verify that the container exits with code 0 or SIGINT."""
        from launch_testing.asserts import assertExitCodes
        allowed = [0, -2]
        if sys.platform == 'win32':
            allowed.append(1)
        assertExitCodes(proc_info, allowed, process=container)
