# Copyright (c) 2026 R. Kent James <kent@caspia.com>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""Tests of piper_tts_worker, with a fake in place of the piper module."""

import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from typing import IO, List, Tuple

import pytest

PACKAGE_DIR = Path(__file__).resolve().parent.parent

# Runs the worker with the piper module replaced by a fake, so no voice models are needed.
# A voice's sample rate is in its .onnx file; it "speaks" each sentence (split at '.') as one
# sample per character, of the character's code. Loads and downloads are logged to stderr.
FAKE_WORKER = """
import sys, types
from dataclasses import dataclass
from pathlib import Path

@dataclass
class Chunk:
    audio_int16_bytes: bytes

class Config:
    def __init__(self, sample_rate):
        self.sample_rate = sample_rate

class PiperVoice:
    def __init__(self, sample_rate):
        self.config = Config(sample_rate)
    @staticmethod
    def load(path, use_cuda=False):
        print('loading', Path(path).name, 'cuda' if use_cuda else 'cpu', file=sys.stderr)
        return PiperVoice(int(Path(path).read_text()))
    def synthesize(self, text):
        for sentence in text.split('.'):
            if sentence:
                yield Chunk(b''.join(ord(c).to_bytes(2, 'little') for c in sentence))

def download_voice(voice, download_dir, force_redownload=False):
    print('downloading', voice, file=sys.stderr)
    (Path(download_dir) / (voice + '.onnx')).write_text('24000')

piper = types.ModuleType('piper')
piper.PiperVoice = PiperVoice
download = types.ModuleType('piper.download_voices')
download.download_voice = download_voice
piper.download_voices = download
sys.modules['piper'] = piper
sys.modules['piper.download_voices'] = download
from audio2_piper_tts.piper_tts_worker import main
main(sys.argv[1:])
"""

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


def run_worker(requests: List[dict], args: List[str], cwd: Path) -> Tuple[List[Frame], str]:
    """Send requests to the worker; return its frames up to the last request's end, and log."""
    env = dict(os.environ)
    env['PYTHONPATH'] = str(PACKAGE_DIR) + os.pathsep + env.get('PYTHONPATH', '')
    worker = subprocess.Popen([sys.executable, '-c', FAKE_WORKER, *args], cwd=cwd,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, env=env)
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
        # Closes stdin, and collects the rest of the log
        _, log = worker.communicate(timeout=30)
        return frames, log.decode()
    finally:
        if worker.poll() is None:
            worker.kill()
            worker.wait()


def samples(text: str) -> bytes:
    return b''.join(ord(c).to_bytes(2, 'little') for c in text)


@pytest.fixture
def workdir(tmp_path: Path) -> Path:
    """Return a working directory with voices in piper_tts_voices/ (the default) and other/."""
    (tmp_path / 'piper_tts_voices').mkdir()
    (tmp_path / 'piper_tts_voices' / 'en_US-joe-medium.onnx').write_text('22050')
    (tmp_path / 'other').mkdir()
    (tmp_path / 'other' / 'en_US-amy-low.onnx').write_text('16000')
    return tmp_path


def test_sentences_streamed_with_default_voice(workdir: Path) -> None:
    pytest.importorskip('audio2_stream_tts_worker')
    frames, log = run_worker([{'op': 'synthesize', 'id': 5, 'text': 'Hi there.Bye'}], [],
                             workdir)
    assert frames[0][0] == b'H'
    assert json.loads(frames[0][1]) == {'protocol': 1, 'voices': ['en_US-joe-medium']}
    assert json.loads(frames[1][1]) == {
        'id': 5, 'samplerate': 22050, 'channels': 1, 'sample_format': 's16'}
    audio = [payload for frame_type, payload in frames if frame_type == b'A']
    assert [piece[4:] for piece in audio] == [samples('Hi there'), samples('Bye')]
    assert all(struct.unpack('<I', piece[:4])[0] == 5 for piece in audio)
    assert json.loads(frames[-1][1]) == {'id': 5, 'error': None}
    assert 'loading en_US-joe-medium.onnx cpu' in log, 'the default voice is loaded at start'


def test_voices_loaded_once_and_errors(workdir: Path) -> None:
    pytest.importorskip('audio2_stream_tts_worker')
    frames, log = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'a', 'voice': 'en_US-amy-low'},
        {'op': 'synthesize', 'id': 2, 'text': 'b', 'voice': 'en_US-amy-low'},
        {'op': 'synthesize', 'id': 3, 'text': 'c', 'voice': 'missing'},
        {'op': 'synthesize', 'id': 4, 'text': 'd',
         'voice': '../piper_tts_voices/en_US-joe-medium'},
    ], ['--data-dir', 'piper_tts_voices', '--data-dir', 'other', '--cuda'], workdir)
    assert json.loads(frames[0][1])['voices'] == ['en_US-amy-low', 'en_US-joe-medium']
    formats = [json.loads(payload) for frame_type, payload in frames if frame_type == b'F']
    assert [(f['id'], f['samplerate']) for f in formats] == [(1, 16000), (2, 16000)]
    ends = [json.loads(payload) for frame_type, payload in frames if frame_type == b'E']
    assert [end['error'] is None for end in ends] == [True, True, False, False]
    assert 'not installed' in ends[2]['error']
    assert 'invalid piper voice' in ends[3]['error']
    assert log.count('loading en_US-amy-low.onnx cuda') == 1


def test_download(workdir: Path) -> None:
    pytest.importorskip('audio2_stream_tts_worker')
    frames, log = run_worker(
        [{'op': 'synthesize', 'id': 1, 'text': 'x', 'voice': 'de_DE-new-medium'}],
        ['--download', '--data-dir', 'downloads'], workdir)
    assert json.loads(frames[-1][1]) == {'id': 1, 'error': None}
    assert json.loads(frames[1][1])['samplerate'] == 24000
    assert 'downloading de_DE-new-medium' in log
    assert (workdir / 'downloads' / 'de_DE-new-medium.onnx').exists()
