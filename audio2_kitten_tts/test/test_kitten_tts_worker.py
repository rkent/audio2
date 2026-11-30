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

"""Tests of kitten_tts_worker through the worker protocol, with the fake kittenml."""

import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from typing import IO, List, Tuple

import pytest

TEST_DIR = Path(__file__).resolve().parent
PACKAGE_DIR = TEST_DIR.parent

Frame = Tuple[bytes, bytes]


def read_exact(stream: IO[bytes], size: int) -> bytes:
    data = b''
    while len(data) < size:
        chunk = stream.read(size - len(data))
        if not chunk:
            raise EOFError('the worker closed its stdout')
        data += chunk
    return data


def read_frame(stream: IO[bytes]) -> Frame:
    header = read_exact(stream, 5)
    (length,) = struct.unpack('<I', header[1:])
    return header[:1], read_exact(stream, length)


def run_worker(requests: List[dict], args: List[str]) -> List[Frame]:
    """Send requests to the worker; return its frames up to the last request's end."""
    pytest.importorskip('audio2_stream_tts_worker')
    env = dict(os.environ)
    env['PYTHONPATH'] = os.pathsep.join(
        [str(TEST_DIR / 'fakes'), str(PACKAGE_DIR), env.get('PYTHONPATH', '')])
    worker = subprocess.Popen(
        [sys.executable, '-m', 'audio2_kitten_tts.kitten_tts_worker', *args],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
    assert worker.stdin is not None and worker.stdout is not None
    try:
        for request in requests:
            worker.stdin.write((json.dumps(request) + '\n').encode())
        worker.stdin.flush()
        # stdin stays open until every request has ended: the worker takes its closing to
        # mean the node is done, and cancels the request it is working on
        frames = [read_frame(worker.stdout)]
        ends = 0
        while ends < len(requests):
            frames.append(read_frame(worker.stdout))
            ends += frames[-1][0] == b'E'
        worker.stdin.close()
        assert worker.wait(timeout=30) == 0
        return frames
    finally:
        if worker.poll() is None:
            worker.kill()
            worker.wait()


def test_sentences_sent_as_synthesized() -> None:
    frames = run_worker(
        [{'op': 'synthesize', 'id': 4, 'text': 'Hello there. Bye!', 'voice': 'de:Paul'}],
        ['--speed', '2.0'])
    assert frames[0][0] == b'H'
    assert json.loads(frames[0][1]) == {
        'protocol': 1, 'voices': ['en:Eleanor', 'en:Max', 'de:Anna', 'de:Paul']}
    assert json.loads(frames[1][1]) == {
        'id': 4, 'samplerate': 24000, 'channels': 1, 'sample_format': 'f32'}
    audio = [payload for frame_type, payload in frames if frame_type == b'A']
    assert all(struct.unpack('<I', piece[:4])[0] == 4 for piece in audio)
    # Each sentence as it is synthesized, with the gap between them; samples are speed / 4
    sizes = [(len(piece) - 4) // 4 for piece in audio]
    assert sizes == [10 * len('Hello there.'), int(0.15 * 24000), 10 * len('Bye!')]
    assert struct.unpack('<f', audio[0][4:8])[0] == pytest.approx(0.5)
    assert json.loads(frames[-1][1]) == {'id': 4, 'error': None}


def test_unknown_voice_reported() -> None:
    frames = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'Hi.', 'voice': 'Nobody'},
        {'op': 'synthesize', 'id': 2, 'text': 'Hi.', 'voice': ''},
    ], ['--voice', 'Eleanor'])
    ends = [json.loads(payload) for frame_type, payload in frames if frame_type == b'E']
    assert ends[0]['id'] == 1
    assert 'no voice' in ends[0]['error']
    assert ends[1] == {'id': 2, 'error': None}
