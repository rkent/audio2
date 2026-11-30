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

"""Tests of audio2_stream_tts.audio and audio2_stream_tts.text."""

import array
import struct
from typing import Iterator

from audio2_stream_tts.audio import frame_bytes, join_sentences, silence, to_bytes, to_wav
from audio2_stream_tts.testing import read_wav
from audio2_stream_tts.text import split_sentences
from audio2_stream_tts_worker import AudioFormat
import pytest

MONO_S16 = AudioFormat(samplerate=16000, channels=1, sample_format='s16')
STEREO_S16 = AudioFormat(samplerate=16000, channels=2, sample_format='s16')
MONO_F32 = AudioFormat(samplerate=8000, channels=1, sample_format='f32')


def test_split_sentences() -> None:
    assert split_sentences('Hello there. How are you?  Fine!') == [
        'Hello there.', 'How are you?', 'Fine!']
    assert split_sentences('One; two: three\nfour') == ['One;', 'two:', 'three', 'four']
    assert split_sentences('A decimal 3.5 is not an end') == ['A decimal 3.5 is not an end']
    assert split_sentences(' ... !! ') == []


def test_frame_bytes() -> None:
    assert frame_bytes(MONO_S16) == 2
    assert frame_bytes(STEREO_S16) == 4
    assert frame_bytes(MONO_F32) == 4


def test_silence_is_whole_frames() -> None:
    # 16000 * 0.0001 is 1.6 frames: one whole frame, not 6.4 bytes
    assert silence(STEREO_S16, 0.0001) == b'\0' * 4
    assert silence(MONO_F32, 0.5) == b'\0' * (4000 * 4)
    assert silence(MONO_S16, 0) == b''


def test_join_sentences() -> None:
    sentences = [[b'a', b'b'], [], [b'', b'c'], [b'd']]
    assert list(join_sentences(sentences, b'-')) == [b'a', b'b', b'-', b'c', b'-', b'd']
    assert list(join_sentences([[b''], [b'x']], b'-')) == [b'x'], 'no pause before the first'
    # Lazy: a sentence is not asked for its audio before the previous one has been used
    asked = []

    def sentence(text: str) -> Iterator[bytes]:
        asked.append(text)
        yield text.encode()

    pieces = join_sentences((sentence(text) for text in ['one', 'two']), b' ')
    assert next(pieces) == b'one'
    assert asked == ['one']


def test_to_bytes() -> None:
    assert to_bytes(b'\1\2', MONO_S16) == b'\1\2'
    assert to_bytes(bytearray(b'\1\2'), MONO_S16) == b'\1\2'
    with pytest.raises(TypeError):
        to_bytes([1, 2], MONO_S16)


def test_to_bytes_numpy() -> None:
    np = pytest.importorskip('numpy')
    floats = np.array([0.5, -2.0], dtype=np.float32)
    assert to_bytes(floats, MONO_S16) == struct.pack('<2h', int(0.5 * 32767), -32767)
    assert to_bytes(floats, MONO_F32) == struct.pack('<2f', 0.5, -2.0), 'floats stay floats'


def test_to_wav_integer() -> None:
    wav = to_wav(STEREO_S16, [struct.pack('<2h', 1, -1), struct.pack('<2h', 2, -2)])
    assert read_wav(wav) == ((16000, 2, 2), [1, -1, 2, -2])


def test_to_wav_float_bytes_become_16_bit() -> None:
    samples = array.array('f', [0.5, 1.5, -1.0]).tobytes()  # The host is little-endian
    params, values = read_wav(to_wav(MONO_F32, [samples]))
    assert params == (8000, 1, 2)
    assert values == [int(0.5 * 32767), 32767, -32767]


def test_to_wav_float_numpy() -> None:
    np = pytest.importorskip('numpy')
    params, values = read_wav(to_wav(MONO_F32, [np.full(3, 0.25, dtype=np.float32)]))
    assert params == (8000, 1, 2)
    assert values == [int(0.25 * 32767)] * 3


def test_to_wav_empty() -> None:
    assert read_wav(to_wav(MONO_S16, [])) == ((16000, 1, 2), [])
