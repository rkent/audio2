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

"""Tests of tiny_tts_worker, with a fake in place of the TinyTTS model."""

import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from typing import IO, List, Tuple

from audio2_tiny_tts.tiny_tts_worker import EDGE_MARGIN_S, split_sentences, trim_silence
import numpy as np
import pytest

PACKAGE_DIR = Path(__file__).resolve().parent.parent

# Runs the worker with audio2_tiny_tts.engine replaced by a fake, so torch is not needed. The
# fake "speaks" 10 samples of 0.5 per character of the sentence, between LEAD samples of
# silence before and TRAIL after, as TinyTTS does.
LEAD = 1000
TRAIL = 2000
FAKE_WORKER = """
import sys, types
import numpy as np
import audio2_tiny_tts
fake = types.ModuleType('audio2_tiny_tts.engine')
fake.SAMPLE_RATE = 44100
fake.SPEAKERS = ['MALE', 'FEMALE']
def resolve_speaker(name, default='MALE'):
    return name.upper() if name.upper() in fake.SPEAKERS else default
def load_model(checkpoint, cuda):
    print('loading the model')  # must go to stderr, not the protocol
    return 'model'
def synthesize_pcm(model, text, speaker='MALE', speed=1.0):
    if speaker != 'FEMALE':
        raise ValueError('expected the FEMALE speaker, not ' + speaker)
    return np.concatenate([np.zeros(LEAD), np.full(10 * len(text), 0.5), np.zeros(TRAIL)])
fake.resolve_speaker = resolve_speaker
fake.load_model = load_model
fake.synthesize_pcm = synthesize_pcm
sys.modules['audio2_tiny_tts.engine'] = fake
audio2_tiny_tts.engine = fake
from audio2_tiny_tts.tiny_tts_worker import main
main(sys.argv[1:])
""".replace('LEAD', str(LEAD)).replace('TRAIL', str(TRAIL))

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
    env = dict(os.environ)
    env['PYTHONPATH'] = str(PACKAGE_DIR) + os.pathsep + env.get('PYTHONPATH', '')
    worker = subprocess.Popen([sys.executable, '-c', FAKE_WORKER, *args],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
    assert worker.stdin is not None and worker.stdout is not None
    try:
        for request in requests:
            worker.stdin.write((json.dumps(request) + '\n').encode())
        worker.stdin.flush()
        # stdin stays open until every request has ended: the worker takes its closing to
        # mean the node is done, and cancels the request it is working on
        frames = []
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


def test_split_sentences() -> None:
    assert split_sentences('Hello there. How are you?  Fine!') == [
        'Hello there.', 'How are you?', 'Fine!']
    assert split_sentences('One; two: three\nfour') == ['One;', 'two:', 'three', 'four']
    assert split_sentences('A decimal 3.5 is not an end') == ['A decimal 3.5 is not an end']
    assert split_sentences(' ... !! ') == []


def test_trim_silence() -> None:
    rate = 1000
    margin = int(EDGE_MARGIN_S * rate)
    speech = np.concatenate([np.full(5, 0.3), np.full(3, -0.001), np.full(5, -0.3)])
    padded = np.concatenate([np.zeros(200), speech, np.zeros(500)])
    trimmed = trim_silence(padded, rate)
    # Quiet samples inside the speech stay; the margin is kept on each side
    assert len(trimmed) == margin + len(speech) + margin
    assert np.array_equal(trimmed[margin:margin + len(speech)], speech)
    # Silence shorter than the margin is kept whole, and none is added where there was none
    assert len(trim_silence(np.concatenate([np.zeros(10), speech]), rate)) == 10 + len(speech)
    assert len(trim_silence(np.zeros(100), rate)) == 0


def test_sentences_sent_as_synthesized() -> None:
    pytest.importorskip('audio2_stream_tts_worker')
    text = 'Hello there. How are you?'
    frames = run_worker(
        [{'op': 'synthesize', 'id': 1, 'text': text, 'voice': 'female'}],
        ['--speed', '1.2', '--sentence-pause', '0.1'])
    types = [frame_type for frame_type, _ in frames]
    assert types[0] == b'H'
    assert json.loads(frames[0][1]) == {'protocol': 1, 'voices': ['MALE', 'FEMALE']}
    assert types[1] == b'F'
    assert json.loads(frames[1][1]) == {
        'id': 1, 'samplerate': 44100, 'channels': 1, 'sample_format': 'f32'}
    audio = [payload for frame_type, payload in frames if frame_type == b'A']
    # Each sentence trimmed to the margin around its speech, with the pause between them;
    # each piece is the request id and then float samples
    margin = int(EDGE_MARGIN_S * 44100)
    pause = int(0.1 * 44100)
    assert [(len(piece) - 4) // 4 for piece in audio] == [
        min(LEAD, margin) + 10 * len('Hello there.') + min(TRAIL, margin),
        pause,
        min(LEAD, margin) + 10 * len('How are you?') + min(TRAIL, margin)]
    assert struct.unpack(f'<{pause}f', audio[1][4:]) == (0.0,) * pause
    assert all(struct.unpack('<I', piece[:4])[0] == 1 for piece in audio)
    assert types[-1] == b'E'
    assert json.loads(frames[-1][1]) == {'id': 1, 'error': None}


def test_default_speaker_and_errors() -> None:
    pytest.importorskip('audio2_stream_tts_worker')
    # Without a voice the --speaker option applies; with MALE, the fake raises
    frames = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'Speak.', 'voice': ''},
        {'op': 'synthesize', 'id': 2, 'text': 'Speak.', 'voice': 'male'},
    ], ['--speaker', 'FEMALE'])
    ends = [json.loads(payload) for frame_type, payload in frames if frame_type == b'E']
    assert ends[0] == {'id': 1, 'error': None}
    assert ends[1]['id'] == 2
    assert 'expected the FEMALE speaker' in ends[1]['error']
