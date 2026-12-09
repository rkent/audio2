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

"""Tests of espeak_tts_worker, against a fake espeak and, if installed, the real one."""

from pathlib import Path
import struct
import sys
from typing import Any, Dict, List, Optional

from audio2_espeak_tts.engine import find_program, parse_wav_header
from audio2_stream_tts import testing
import pytest

PACKAGE_DIR = Path(__file__).resolve().parent.parent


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


def write_fake_espeak(directory: Path) -> str:
    """Write the fake espeak to directory; return the program to run."""
    path = directory / 'fake-espeak'
    path.write_text(FAKE_ESPEAK.format(python=sys.executable), encoding='utf-8')
    path.chmod(0o755)
    if sys.platform != 'win32':
        return str(path)
    # Windows runs no #! scripts, but it runs a .cmd file, which here runs the script with Python
    wrapper = directory / 'fake-espeak.cmd'
    wrapper.write_text(f'@"{sys.executable}" "{path}" %*\r\n', encoding='utf-8')
    return str(wrapper)


@pytest.fixture
def fake_espeak(tmp_path: Path) -> str:
    return write_fake_espeak(tmp_path)


def run_worker(requests: List[Dict[str, Any]], args: List[str]) -> testing.WorkerRun:
    return testing.run_worker(
        testing.python_worker('audio2_espeak_tts.espeak_tts_worker', *args), requests,
        pythonpath=[str(PACKAGE_DIR)])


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
    run = run_worker([{'op': 'synthesize', 'id': 3, 'text': text, 'voice': ''}],
                     ['--program', fake_espeak])
    assert run.hello == {'protocol': 1, 'voices': []}, 'the fake lists no voices'
    assert run.formats == [{'id': 3, 'samplerate': 22050, 'channels': 1, 'sample_format': 's16'}]
    assert len(run.audio_frames(3)) > 1, 'audio is passed on as it arrives'
    assert run.audio(3) == struct.pack(f'<{len(text)}h', *[ord(c) for c in text])
    assert run.ends == [{'id': 3, 'error': None}]


def test_voice_and_speed(fake_espeak: str) -> None:
    # The request's voice overrides --voice; --speed always applies
    run = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'a', 'voice': ''},
        {'op': 'synthesize', 'id': 2, 'text': 'b', 'voice': 'bad'},
        {'op': 'synthesize', 'id': 3, 'text': 'c', 'voice': '--help'},
    ], ['--program', fake_espeak, '--voice', 'slow', '--speed', '120'])
    assert [(f['id'], f['samplerate']) for f in run.formats] == [(1, 16000)]
    assert run.ends[0] == {'id': 1, 'error': None}
    assert run.ends[1]['id'] == 2
    assert 'failed with code 1' in run.ends[1]['error']
    assert run.ends[2]['id'] == 3
    assert 'invalid espeak voice' in run.ends[2]['error']


def test_missing_program_reported() -> None:
    run = run_worker([], ['--program', 'espeak_tts_worker_no_such_program'])
    assert 'is not installed' in run.hello['error']


@pytest.mark.skipif(find_program() is None, reason='espeak is not installed')
def test_real_espeak() -> None:
    run = run_worker([{'op': 'synthesize', 'id': 1, 'text': 'hello from the test'}], [])
    assert 'en' in run.hello['voices'] or 'en-us' in run.hello['voices']
    assert run.formats == [{'id': 1, 'samplerate': 22050, 'channels': 1, 'sample_format': 's16'}]
    assert len(run.audio(1)) // 2 > 22050 // 2, 'about a second of speech'
    assert run.ends == [{'id': 1, 'error': None}]
