#!/usr/bin/env python3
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
A text-to-speech worker for tests, using audio2_stream_tts_worker.

It plays 0.1 s of tone per word of the text, at 16000 Hz, in pieces of 250 frames. The voice
selects other behaviour:

- stereo: two channels
- numpy: the pieces are float32 NumPy arrays
- endless: pieces until the request is cancelled
- hang: one piece, then a wait that ignores cancellation
- crash: one piece, then the worker exits
- error: synthesize raises
- badrate: reports a samplerate the node cannot play

With FAKE_TTS_WORKER_FAIL_START set, creating the engine fails.
"""

import math
import os
import struct
import sys
import time

from audio2_stream_tts_worker import AudioFormat, serve

RATE = 16000
FRAMES_PER_WORD = 1600
PIECE_FRAMES = 250


class FakeEngine:
    """Tone engine whose behaviour is selected by the voice."""

    def __init__(self):
        if os.environ.get('FAKE_TTS_WORKER_FAIL_START'):
            raise RuntimeError('model missing')
        # Neither may reach the protocol stream
        print('fake_tts_worker: print() goes to stderr')
        os.write(1, b'fake_tts_worker: a write to fd 1 goes to stderr\n')

    def voices(self):
        return ['tone', 'stereo', 'numpy', 'endless', 'hang', 'crash', 'error', 'badrate']

    def synthesize(self, request):
        voice = request.voice
        if voice == 'error':
            raise ValueError('bad voice')
        channels = 2 if voice == 'stereo' else 1
        audio_format = AudioFormat(samplerate=12345 if voice == 'badrate' else RATE,
                                   channels=channels, sample_format='s16')
        total = FRAMES_PER_WORD * len(request.text.split())
        return audio_format, self.pieces(voice, total, channels)

    def pieces(self, voice, total, channels):
        frame = 0
        while voice == 'endless' or frame < total:
            count = PIECE_FRAMES if voice == 'endless' else min(PIECE_FRAMES, total - frame)
            values = [math.sin(2 * math.pi * 440 * (frame + i) / RATE) * 0.25
                      for i in range(count)]
            frame += count
            if voice == 'numpy':
                import numpy as np
                yield np.array(values, dtype=np.float32)
            else:
                samples = [int(v * 32767) for v in values for _ in range(channels)]
                yield struct.pack(f'<{len(samples)}h', *samples)
            if voice == 'endless':
                time.sleep(0.005)
            elif voice == 'hang':
                time.sleep(60)
            elif voice == 'crash':
                sys.stderr.flush()
                os._exit(3)


def main():
    serve(FakeEngine)


if __name__ == '__main__':
    main()
