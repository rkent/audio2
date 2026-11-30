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

"""
Audio helpers for text-to-speech engines.

Audio is a stream of pieces in an AudioFormat (from audio2_stream_tts_worker): each piece is
bytes in that format, or a NumPy array (floats from -1.0 to 1.0, converted to the format). NumPy
is imported only for NumPy pieces.
"""

import array
import struct
import sys
from typing import Any, Iterable, Iterator

from audio2_stream_tts_worker import AudioFormat

# Bits per sample, and WAV format tag (1 PCM, 3 IEEE float), of each sample format
SAMPLE_FORMATS = {'s16': (16, 1), 's32': (32, 1), 'f32': (32, 3)}
# NumPy dtype of each sample format (the protocol is little-endian)
SAMPLE_DTYPES = {'s16': '<i2', 's32': '<i4', 'f32': '<f4'}


def frame_bytes(audio_format: AudioFormat) -> int:
    """Return the bytes of one frame (a sample of each channel) of audio_format."""
    return audio_format.channels * SAMPLE_FORMATS[audio_format.sample_format][0] // 8


def to_bytes(piece: Any, audio_format: AudioFormat) -> bytes:
    """Convert one piece of audio to bytes in audio_format."""
    if isinstance(piece, (bytes, bytearray, memoryview)):
        return bytes(piece)
    if hasattr(piece, 'astype'):  # A NumPy array
        import numpy as np
        dtype = np.dtype(SAMPLE_DTYPES[audio_format.sample_format])
        samples = np.asarray(piece)
        if dtype.kind == 'i' and samples.dtype.kind == 'f':
            # Floats are -1.0 to 1.0; scale them to the integer range
            scale = float(np.iinfo(dtype).max)
            samples = np.clip(samples, -1.0, 1.0) * scale
        return samples.astype(dtype).tobytes()
    raise TypeError(f'audio piece must be bytes or a NumPy array, not {type(piece).__name__}')


def silence(audio_format: AudioFormat, seconds: float) -> bytes:
    """
    Return seconds of silence in audio_format.

    It is a whole number of frames, so the audio after it is not shifted part of a sample.
    """
    return bytes(int(audio_format.samplerate * seconds) * frame_bytes(audio_format))


def join_sentences(sentences: Iterable[Iterable[Any]], pause: Any) -> Iterator[Any]:
    """
    Yield the pieces of each sentence, with pause between sentences.

    Empty pieces are dropped, and so a sentence with no audio gets no pause.
    """
    spoken = False
    for pieces in sentences:
        first = True
        for piece in pieces:
            if len(piece) == 0:
                continue
            if first and spoken:
                yield pause
            first = False
            spoken = True
            yield piece


def _float_to_s16(data: bytes) -> bytes:
    """Convert little-endian float32 samples (-1.0 to 1.0) to 16-bit ones, without NumPy."""
    floats = array.array('f')
    floats.frombytes(data)
    if sys.byteorder != 'little':
        floats.byteswap()
    ints = array.array('h', (int(max(-1.0, min(1.0, x)) * 32767) for x in floats))
    if sys.byteorder != 'little':
        ints.byteswap()
    return ints.tobytes()


def to_wav(audio_format: AudioFormat, pieces: Iterable[Any]) -> bytes:
    """
    Return pieces of audio in audio_format as a WAV file.

    Float audio is written as 16-bit integers, which more programs play; integer audio is
    written as it is.
    """
    out_format = audio_format
    if audio_format.sample_format == 'f32':
        out_format = AudioFormat(samplerate=audio_format.samplerate,
                                 channels=audio_format.channels, sample_format='s16')
    data = bytearray()
    for piece in pieces:
        is_bytes = isinstance(piece, (bytes, bytearray, memoryview))
        if audio_format.sample_format == 'f32' and is_bytes:
            data += _float_to_s16(bytes(piece))
        else:
            data += to_bytes(piece, out_format)
    bits, tag = SAMPLE_FORMATS[out_format.sample_format]
    block = frame_bytes(out_format)
    fmt = struct.pack('<HHIIHH', tag, out_format.channels, out_format.samplerate,
                      out_format.samplerate * block, block, bits)
    pad = b'\0' * (len(data) & 1)
    return (b'RIFF' + struct.pack('<I', 4 + 8 + len(fmt) + 8 + len(data) + len(pad)) + b'WAVE' +
            b'fmt ' + struct.pack('<I', len(fmt)) + fmt +
            b'data' + struct.pack('<I', len(data)) + bytes(data) + pad)
