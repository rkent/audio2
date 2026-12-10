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
WhisperLiveKit's speech-to-text, a whole recording at a time.

WhisperLiveKit transcribes a stream as it arrives. Each request is a stream of its own: its
audio is fed to an AudioProcessor as fast as it takes it, the stream is ended, and the text of
the processor's last result is the transcript, as WhisperLiveKit's own
/v1/audio/transcriptions does. All requests share one TranscriptionEngine, which holds the
model.
"""

import asyncio
import logging
import math
import os
from typing import Any, List, Optional, Sequence

import numpy as np

from .server import SAMPLE_RATE, Segment, Transcript, TranscriptionError

_LOGGER = logging.getLogger(__name__)

# Audio fed to the processor at once, in samples
FEED_SAMPLES = SAMPLE_RATE
# Smallest token probability counted, so that a probability of 0 has a finite logarithm
MIN_PROBABILITY = 1e-10
# WhisperLiveKit's speaker of a segment that is silence
SILENCE_SPEAKER = -2
# Values of WlkTranscriber's device
DEVICES = ('cpu', 'auto')


def segment_logprob(tokens: Optional[Sequence[Any]]) -> Optional[float]:
    """Return the mean log probability of the tokens with text, or None if any has none."""
    probabilities = [token.probability for token in tokens or () if (token.text or '').strip()]
    if not probabilities or any(p is None for p in probabilities):
        return None
    return sum(math.log(max(float(p), MIN_PROBABILITY)) for p in probabilities) / len(
        probabilities)


def transcript_of(lines: Sequence[Any], language: Optional[str]) -> Transcript:
    """
    Return the transcript of the lines (Segments) of WhisperLiveKit's result.

    Its language is language, if given; else the language detected in the first segment that
    reports one.
    """
    segments: List[Segment] = []
    detected = None
    for line in lines:
        if line.speaker == SILENCE_SPEAKER or not (line.text or '').strip():
            continue
        segments.append(Segment(float(line.start), float(line.end), line.text.strip(),
                                segment_logprob(getattr(line, 'tokens', None))))
        detected = detected or getattr(line, 'detected_language', None)
    return Transcript(segments, language or detected)


class WlkTranscriber:
    """
    WhisperLiveKit's TranscriptionEngine, which transcribes requests one recording at a time.

    It is configured as WhisperLiveKit's server is, by its command-line options (argv, as in
    ["--model", "base"]); the options of the server itself, such as --host, have no effect.
    Creating it loads the model, which is downloaded if it is not already.

    device is "cpu" or "auto". WhisperLiveKit uses a GPU whenever CUDA finds one, which fails
    where CUDA's libraries are not installed, as with the CPU build of torch; "cpu" hides the
    GPUs from CUDA, in the whole process (CUDA_VISIBLE_DEVICES), before the model is loaded.
    """

    def __init__(self, argv: Sequence[str], device: str = 'cpu') -> None:
        if device not in DEVICES:
            raise ValueError(f'device must be one of {", ".join(DEVICES)}, not "{device}"')
        if device == 'cpu':
            os.environ['CUDA_VISIBLE_DEVICES'] = ''
        from whisperlivekit import parse_args, TranscriptionEngine

        try:
            self.config = parse_args(list(argv))
        except SystemExit:
            raise ValueError(f'WhisperLiveKit does not take the options {list(argv)}') from None
        self.engine = TranscriptionEngine(config=self.config)
        self.model = str(self.config.model_size)
        self.backend = str(self.config.backend)
        # The language of requests that give none: a code, or "auto" to detect it
        self.language = str(self.config.lan)

    def timeout(self, duration: float) -> float:
        """Return how long the transcription of duration seconds of audio may take."""
        configured = float(getattr(self.config, 'rest_timeout', 0) or 0)
        return configured if configured > 0 else max(120.0, duration * 2.5)

    async def transcribe(self, audio: Any, language: Optional[str],
                         prompt: Optional[str]) -> Transcript:
        """Return the transcript of audio (see server.Transcriber)."""
        from whisperlivekit import AudioProcessor
        from whisperlivekit.processing_queue import PipelineClosed, PipelineOverloaded

        pcm = (np.clip(audio, -1.0, 1.0) * 32767.0).astype('<i2').tobytes()
        duration = len(audio) / SAMPLE_RATE
        # A ValueError (such as a prompt the backend cannot use) is a bad request
        processor = AudioProcessor(transcription_engine=self.engine, language=language,
                                   context=prompt, pcm_input=True)
        results: Any = None
        last: List[Any] = []

        async def collect() -> None:
            async for result in results:
                if result.status == 'error':
                    overloaded = getattr(processor, 'overload_error', None)
                    raise TranscriptionError(result.error or 'transcription failed',
                                             503 if overloaded else 500)
                last[:] = [result]

        async def run() -> None:
            nonlocal results
            results = await processor.create_tasks()
            collector = asyncio.ensure_future(collect())
            try:
                step = FEED_SAMPLES * 2
                for offset in range(0, len(pcm), step):
                    await processor.process_audio(pcm[offset:offset + step])
                    # Let the processor's tasks run while a long recording is fed
                    await asyncio.sleep(0)
                    if collector.done():
                        break
                if not collector.done():
                    await processor.process_audio(b'')
                await collector
            finally:
                if not collector.done():
                    collector.cancel()
                await asyncio.gather(collector, return_exceptions=True)

        limit = self.timeout(duration)
        try:
            await asyncio.wait_for(run(), limit)
        except asyncio.TimeoutError:
            raise TranscriptionError(
                f'the transcription of {duration:.1f} s of audio did not finish in {limit:.0f} s '
                '(see --rest-timeout)', 504) from None
        except (PipelineClosed, PipelineOverloaded) as error:
            overloaded = getattr(processor, 'overload_error', None)
            raise TranscriptionError(overloaded or str(error) or type(error).__name__,
                                     503 if overloaded else 500) from None
        finally:
            await processor.cleanup()
        lines = getattr(last[0], 'lines', []) if last else []
        return transcript_of(lines, language or (None if self.language == 'auto'
                                                 else self.language))
