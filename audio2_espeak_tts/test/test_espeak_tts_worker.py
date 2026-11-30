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

"""Tests of espeak_tts_worker, against a fake espeak and, if installed, the real one."""

import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from typing import IO, List, Optional, Tuple

from audio2_espeak_tts.espeak import parse_wav_header
import pytest

PACKAGE_DIR = Path(__file__).resolve().parent.parent

Frame = Tuple[bytes, bytes]


def make_wav(samples: List[int], samplerate: int = 22050, channels: int = 1,
             data_size: Optional[int] = None) -> bytes:
    """
    Return a 16-bit WAV file of samples.

    It has an odd-sized chunk before the format, which must be skipped with its padding byte,
    and data_size in place of the true size of the audio if given.
    """
    audio = struct.pack(f'<{len(samples)}h', *samples)
    fmt = struct.pack('<HHIIHH', 1, channels, samplerate, samplerate * channels * 2,
                      channels * 2, 16)
    return (b'RIFF' + struct.pack('<I', 0) + b'WAVE' +
            b'LIST' + struct.pack('<I', 3) + b'abc\0' +
            b'fmt ' + struct.pack('<I', len(fmt)) + fmt +
            b'data' + struct.pack('<I', len(audio) if data_size is None else data_size) + audio)


# Stands in for espeak: checks its arguments, then writes the text's characters as samples, in
# a WAV file of unknown length (as espeak writes to a pipe), in pieces that split samples
FAKE_ESPEAK = """#!{python}
import struct, sys, time
args = sys.argv[1:]
text = sys.stdin.buffer.read().decode('utf-8')
if args[:2] != ['--stdout', '--stdin']:
    sys.exit(2)
if args[2:4] == ['-v', 'bad']:
    print('Error: The specified espeak-ng voice does not exist.', file=sys.stderr)
    sys.exit(1)
samplerate = 16000 if args[2:] == ['-v', 'slow', '-s', '120'] else 22050
fmt = struct.pack('<HHIIHH', 1, 1, samplerate, samplerate * 2, 2, 16)
audio = struct.pack(f'<{{len(text)}}h', *[ord(c) for c in text])
wav = (b'RIFF' + struct.pack('<I', 0x7ffff024) + b'WAVE' + b'fmt ' + struct.pack('<I', 16) +
       fmt + b'data' + struct.pack('<I', 0x7ffff000) + audio)
out = sys.stdout.buffer
for start in range(0, len(wav), 7):
    out.write(wav[start:start + 7]); out.flush()
    time.sleep(0.001)
"""


@pytest.fixture
def fake_espeak(tmp_path: Path) -> str:
    path = tmp_path / 'fake-espeak'
    path.write_text(FAKE_ESPEAK.format(python=sys.executable))
    path.chmod(0o755)
    return str(path)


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
    env = dict(os.environ)
    env['PYTHONPATH'] = str(PACKAGE_DIR) + os.pathsep + env.get('PYTHONPATH', '')
    worker = subprocess.Popen(
        [sys.executable, '-m', 'audio2_espeak_tts.espeak_tts_worker', *args],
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
        while ends < len(requests) and frames[0][0] == b'H' and 'error' not in json.loads(
                frames[0][1]):
            frames.append(read_frame(worker.stdout))
            ends += frames[-1][0] == b'E'
        worker.stdin.close()
        worker.wait(timeout=30)
        return frames
    finally:
        if worker.poll() is None:
            worker.kill()
            worker.wait()


def audio_of(frames: List[Frame], request_id: int) -> bytes:
    pieces = [payload for frame_type, payload in frames if frame_type == b'A']
    assert all(struct.unpack('<I', piece[:4])[0] == request_id for piece in pieces)
    return b''.join(piece[4:] for piece in pieces)


def test_parse_wav_header() -> None:
    wav = make_wav([1, 2, 3], samplerate=16000, channels=1)
    # Every prefix short of the audio needs more data
    for end in range(len(wav) - 6):
        assert parse_wav_header(wav[:end]) is None, end
    parsed = parse_wav_header(wav)
    assert parsed is not None
    header, offset = parsed
    assert (header.audio_format.samplerate, header.audio_format.channels,
            header.audio_format.sample_format) == (16000, 1, 's16')
    assert header.data_size == 6
    assert header.frame_bytes == 2
    assert wav[offset:] == struct.pack('<3h', 1, 2, 3)


def test_parse_wav_header_placeholder_size() -> None:
    # What espeak writes to a pipe, where it cannot know the length
    parsed = parse_wav_header(make_wav([0] * 4, channels=2, data_size=0x7ffff000))
    assert parsed is not None
    assert parsed[0].data_size is None
    assert parsed[0].frame_bytes == 4


def test_parse_wav_header_rejects_other_data() -> None:
    with pytest.raises(ValueError):
        parse_wav_header(b'this is not a sound file at all')
    unsupported = bytearray(make_wav([0]))
    struct.pack_into('<H', unsupported, 12 + 12 + 8 + 14, 8)  # 8 bits per sample
    with pytest.raises(ValueError, match='unsupported'):
        parse_wav_header(bytes(unsupported))


def test_streams_espeak_audio(fake_espeak: str) -> None:
    text = 'Hello, wörld'
    frames = run_worker([{'op': 'synthesize', 'id': 3, 'text': text, 'voice': ''}],
                        ['--program', fake_espeak])
    types = [frame_type for frame_type, _ in frames]
    assert types[0] == b'H'
    assert json.loads(frames[0][1]) == {'protocol': 1, 'voices': []}  # The fake lists none
    assert types[1] == b'F'
    assert json.loads(frames[1][1]) == {
        'id': 3, 'samplerate': 22050, 'channels': 1, 'sample_format': 's16'}
    assert types.count(b'A') > 1, 'audio is passed on as it arrives'
    assert audio_of(frames, 3) == struct.pack(f'<{len(text)}h', *[ord(c) for c in text])
    assert types[-1] == b'E'
    assert json.loads(frames[-1][1]) == {'id': 3, 'error': None}


def test_voice_and_speed(fake_espeak: str) -> None:
    # The request's voice overrides --voice; --speed always applies
    frames = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'a', 'voice': ''},
        {'op': 'synthesize', 'id': 2, 'text': 'b', 'voice': 'bad'},
        {'op': 'synthesize', 'id': 3, 'text': 'c', 'voice': '--help'},
    ], ['--program', fake_espeak, '--voice', 'slow', '--speed', '120'])
    formats = [json.loads(payload) for frame_type, payload in frames if frame_type == b'F']
    ends = [json.loads(payload) for frame_type, payload in frames if frame_type == b'E']
    assert [f['id'] for f in formats] == [1]
    assert formats[0]['samplerate'] == 16000
    assert ends[0] == {'id': 1, 'error': None}
    assert ends[1]['id'] == 2
    assert 'failed with code 1' in ends[1]['error']
    assert ends[2]['id'] == 3
    assert 'invalid espeak voice' in ends[2]['error']


def test_missing_program_reported() -> None:
    frames = run_worker([], ['--program', 'espeak_tts_worker_no_such_program'])
    assert frames[0][0] == b'H'
    assert 'is not installed' in json.loads(frames[0][1])['error']


@pytest.mark.skipif(not (shutil.which('espeak-ng') or shutil.which('espeak')),
                    reason='espeak is not installed')
def test_real_espeak() -> None:
    frames = run_worker([{'op': 'synthesize', 'id': 1, 'text': 'hello from the test'}], [])
    formats = [json.loads(payload) for frame_type, payload in frames if frame_type == b'F']
    assert formats == [{'id': 1, 'samplerate': 22050, 'channels': 1, 'sample_format': 's16'}]
    assert len(audio_of(frames, 1)) // 2 > 22050 // 2, 'about a second of speech'
    assert json.loads(frames[-1][1]) == {'id': 1, 'error': None}
