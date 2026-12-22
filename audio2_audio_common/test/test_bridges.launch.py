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


"""Both bridges, and the audio_common transport, each with a test node on the other side."""

import contextlib
import math
import os
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest

from audio2_stream_msgs.msg import AudioChunk, StreamHeader

from audio_common_msgs.msg import AudioData, AudioDataStamped, AudioInfo

import domain_coordinator

import launch

from launch_ros.actions import Node as LaunchNode

import launch_testing
from launch_testing.actions import ReadyToTest

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from unique_identifier_msgs.msg import UUID


_domain_reservation = contextlib.ExitStack()
DOMAIN_ID = _domain_reservation.enter_context(domain_coordinator.domain_id())
# Find only this computer's nodes, as in audio2_stream's tests
LOCALHOST_ENV = ({'ROS_LOCALHOST_ONLY': '1'} if os.environ.get('ROS_DISTRO') == 'humble'
                 else {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'})
os.environ.update(LOCALHOST_ENV)

SOURCE_RATE = 48000
FRAMES = 480  # 10 ms
CHUNKS = 50  # 0.5 s

# Where the record node, on the audio_common transport, writes what it hears
RECORD_DIR = Path(tempfile.mkdtemp(prefix='audio2_audio_common_test_'))
# Named by the stream's description, which the transport makes from the topic
RECORD_PATH = RECORD_DIR / 'audio_common_transport_audio.wav'


def tone_s16(frames, channels, rate, start=0):
    """Return frames of a 440 Hz sine, as interleaved 16-bit little-endian samples."""
    samples = []
    for frame in range(start, start + frames):
        value = int(0.3 * 32767 * math.sin(2 * math.pi * 440 * frame / rate))
        samples.extend([value] * channels)
    return struct.pack(f'<{len(samples)}h', *samples)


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
    """Launch both bridges, and a record node on the audio_common transport."""
    env = {'ROS_DOMAIN_ID': str(DOMAIN_ID), **LOCALHOST_ENV}
    to_audio_common = LaunchNode(
        package='audio2_audio_common',
        executable='audio2_to_audio_common',
        parameters=[{
            'chunk_topic': 'to_chunks',
            'audio_topic': 'to_audio',
            'stamped_topic': 'to_audio_stamped',
            'info_topic': 'to_audio_info',
        }],
        additional_env=env, output='screen', emulate_tty=True)
    from_audio_common = LaunchNode(
        package='audio2_audio_common',
        executable='audio_common_to_audio2',
        parameters=[{
            'audio_topic': 'from_audio',
            'info_topic': 'from_audio_info',
            'chunk_topic': 'from_chunks',
            'frame_id': 'mic_link',
            'idle_timeout': 0.5,
        }],
        additional_env=env, output='screen', emulate_tty=True)
    # Listens to audio_common audio directly, by the audio_common transport plugin
    record = LaunchNode(
        package='audio2_stream',
        executable='audio2_record_node',
        parameters=[{
            'audio_transport': 'audio_common',
            'audio_topics': ['transport_audio'],
            'file_pattern': str(RECORD_DIR / '{description}.wav'),
            'audio_common.info_topic': 'transport_audio_info',
            'audio_common.idle_timeout': 0.5,
        }],
        additional_env=env, output='screen', emulate_tty=True)
    return launch.LaunchDescription([to_audio_common, from_audio_common, record,
                                     ReadyToTest()]), {
        'to_audio_common': to_audio_common, 'from_audio_common': from_audio_common,
        'record': record}


class TestBridges(unittest.TestCase):
    """Audio crosses each bridge whole, in the format the other side expects."""

    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 in the nodes' domain."""
        rclpy.init(domain_id=DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        """Shut down ROS 2."""
        rclpy.shutdown()

    def setUp(self):
        """Create a node to publish from and receive with."""
        self.node = Node('test_audio_common_bridges')

    def tearDown(self):
        """Destroy the test node."""
        self.node.destroy_node()

    def wait_for_subscriber(self, publisher):
        """Wait until the bridge subscribes to publisher's topic."""
        deadline = time.time() + 10.0
        while publisher.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        self.assertGreater(publisher.get_subscription_count(), 0, publisher.topic_name)

    def spin_until(self, condition, timeout=10.0):
        """Spin the test node until condition() is true, or timeout seconds pass."""
        deadline = time.time() + timeout
        while not condition() and time.time() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return condition()

    def test_audio2_to_audio_common(self):
        """48 kHz stereo chunks come out as 16 kHz mono S16LE, with AudioInfo and headers."""
        audio = []
        stamped = []
        infos = []
        self.node.create_subscription(AudioData, 'to_audio', audio.append, 100)
        self.node.create_subscription(AudioDataStamped, 'to_audio_stamped', stamped.append, 100)
        # AudioInfo is kept for subscribers that come later
        self.node.create_subscription(
            AudioInfo, 'to_audio_info', infos.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        publisher = self.node.create_publisher(AudioChunk, 'to_chunks', 100)
        self.wait_for_subscriber(publisher)

        uuid = UUID(uuid=list(os.urandom(16)))
        for sequence in range(1, CHUNKS + 2):
            chunk = AudioChunk()
            chunk.header.frame_id = 'speaker_link'
            chunk.stream.uuid = uuid
            chunk.stream.description = 'bridge test'
            if sequence > CHUNKS:
                chunk.stream.sequence = StreamHeader.SEQUENCE_EOS
            else:
                chunk.stream.sequence = sequence
                chunk.stream.encoding = StreamHeader.ENCODING_PCM_S16LE
                chunk.stream.sample_rate = SOURCE_RATE
                chunk.stream.channels = 2
                chunk.data = tone_s16(FRAMES, 2, SOURCE_RATE, (sequence - 1) * FRAMES)
            publisher.publish(chunk)
            time.sleep(0.002)

        expected_bytes = CHUNKS * FRAMES // 3 * 2  # at 16 kHz, mono, 2 bytes a sample

        def received():
            return sum(len(message.data) for message in audio)

        def received_stamped():
            return sum(len(message.audio.data) for message in stamped)
        # The end of the stream flushes the resampler: wait for the last of the audio
        self.spin_until(lambda: infos and received() >= expected_bytes - 256 and
                        received_stamped() == received())
        self.spin_until(lambda: False, timeout=0.5)
        # Resampled, with what the resampler held pushed out at the end of the stream, which
        # pads it with a few milliseconds of silence
        self.assertAlmostEqual(received(), expected_bytes, delta=256)
        self.assertEqual(sum(len(m.audio.data) for m in stamped), received())
        self.assertEqual(stamped[0].header.frame_id, 'speaker_link')
        self.assertEqual(len(infos), 1)
        info = infos[0]
        self.assertEqual((info.channels, info.sample_rate, info.sample_format, info.coding_format),
                         (1, 16000, 'S16LE', 'wave'))
        self.assertEqual(info.bitrate, 16000 * 16)

    def test_audio_common_to_audio2(self):
        """AudioData, in pieces that split frames, becomes one stream, ended when idle."""
        chunks = []
        self.node.create_subscription(AudioChunk, 'from_chunks', chunks.append, 100)
        publisher = self.node.create_publisher(AudioData, 'from_audio', 100)
        info_publisher = self.node.create_publisher(AudioInfo, 'from_audio_info', 10)
        self.wait_for_subscriber(publisher)
        self.wait_for_subscriber(info_publisher)

        # Stereo 22050 Hz, as AudioInfo says
        info_publisher.publish(AudioInfo(channels=2, sample_rate=22050, sample_format='S16LE',
                                         bitrate=22050 * 32, coding_format='wave'))
        time.sleep(0.5)
        data = tone_s16(2205, 2, 22050)
        # Pieces of 1001 bytes: most end within a frame
        for start in range(0, len(data), 1001):
            publisher.publish(AudioData(data=list(data[start:start + 1001])))
            time.sleep(0.002)

        def ended():
            return chunks and chunks[-1].stream.sequence == StreamHeader.SEQUENCE_EOS
        self.assertTrue(self.spin_until(ended), 'the stream should end after idle_timeout')
        audio = chunks[:-1]
        self.assertEqual(b''.join(bytes(c.data) for c in audio), data)
        self.assertEqual([c.stream.sequence for c in audio], list(range(1, len(audio) + 1)))
        for chunk in chunks:
            self.assertEqual(bytes(chunk.stream.uuid.uuid), bytes(chunks[0].stream.uuid.uuid))
            self.assertEqual(chunk.header.frame_id, 'mic_link')
        for chunk in audio:
            self.assertEqual(chunk.stream.encoding, StreamHeader.ENCODING_PCM_S16LE)
            self.assertEqual((chunk.stream.sample_rate, chunk.stream.channels), (22050, 2))
            self.assertEqual(len(chunk.data) % 4, 0, 'whole frames only')

        # MP3, which the bridge cannot take, stops it
        info_publisher.publish(AudioInfo(channels=1, sample_rate=16000, sample_format='S16LE',
                                         bitrate=128000, coding_format='mp3'))
        time.sleep(0.5)
        count = len(chunks)
        publisher.publish(AudioData(data=list(tone_s16(160, 1, 16000))))
        self.spin_until(lambda: False, timeout=1.0)
        self.assertEqual(len(chunks), count, 'MP3 audio is dropped')

    def test_audio_common_transport(self):
        """A record node on the audio_common transport records AudioData, as AudioInfo says."""
        publisher = self.node.create_publisher(AudioData, 'transport_audio', 100)
        info_publisher = self.node.create_publisher(AudioInfo, 'transport_audio_info', 10)
        self.wait_for_subscriber(publisher)
        self.wait_for_subscriber(info_publisher)

        info_publisher.publish(AudioInfo(channels=2, sample_rate=22050, sample_format='S16LE',
                                         bitrate=22050 * 32, coding_format='wave'))
        time.sleep(0.5)
        data = tone_s16(2205, 2, 22050)
        # Pieces that split frames, as in test_audio_common_to_audio2
        for start in range(0, len(data), 1001):
            publisher.publish(AudioData(data=list(data[start:start + 1001])))
            time.sleep(0.002)

        def recorded():
            return RECORD_PATH.exists() and wav_info(RECORD_PATH) == (22050, 2, 2205)
        deadline = time.time() + 10.0
        while not recorded() and time.time() < deadline:
            time.sleep(0.1)
        self.assertTrue(RECORD_PATH.exists(), f'no recording among {list(RECORD_DIR.iterdir())}')
        self.assertEqual(wav_info(RECORD_PATH), (22050, 2, 2205))


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):
    """The bridges and the record node exit cleanly."""

    def test_exit_code(self, proc_info, to_audio_common, from_audio_common, record):
        """Verify that each node exits with code 0 or SIGINT."""
        from launch_testing.asserts import assertExitCodes
        allowed = [0, -2]
        if sys.platform == 'win32':
            allowed.append(1)
        assertExitCodes(proc_info, allowed, process=to_audio_common)
        assertExitCodes(proc_info, allowed, process=from_audio_common)
        assertExitCodes(proc_info, allowed, process=record)
