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

"""The TinyTTS engine, shared by the HTTP server and the worker."""

from typing import Any, Iterator, List, Optional, Tuple

from audio2_stream_tts.audio import join_sentences
from audio2_stream_tts.text import split_sentences
from audio2_stream_tts_worker import AudioFormat
import numpy as np

# Samples quieter than this (about -46 dBFS) at the edges of a sentence are trimmed as silence
SILENCE_THRESHOLD = 0.005
# Kept on each side of the speech when trimming, so soft starts and endings are not cut off
EDGE_MARGIN_S = 0.03
# With the margins, about the 0.15 to 0.25 s pause TinyTTS makes between sentences of one text
DEFAULT_SENTENCE_PAUSE_S = 0.2


def trim_silence(samples: np.ndarray, samplerate: int,
                 threshold: float = SILENCE_THRESHOLD,
                 margin_s: float = EDGE_MARGIN_S) -> np.ndarray:
    """Return samples without the silence at either end, apart from a short margin."""
    loud = np.abs(samples) > threshold
    if not loud.any():
        return samples[:0]
    first = int(np.argmax(loud))
    last = len(loud) - 1 - int(np.argmax(loud[::-1]))
    margin = int(margin_s * samplerate)
    return samples[max(0, first - margin):last + 1 + margin]


class TinyEngine:
    """
    The TinyTTS model, loaded once.

    Voices are TinyTTS's speakers (MALE, FEMALE), in any case; OpenAI voice names and unknown
    ones give the default speaker. Each sentence is synthesized on its own, trimmed of the
    silence TinyTTS puts around it, and followed by sentence_pause seconds of silence.
    """

    def __init__(self, checkpoint: Optional[str] = None, cuda: bool = False,
                 speaker: str = '', speed: float = 1.0,
                 sentence_pause: float = DEFAULT_SENTENCE_PAUSE_S):
        # Imported here, as torch is slow to load, and the tests replace it
        from audio2_tiny_tts import model
        self.model = model
        self.speaker = model.resolve_speaker(speaker) if speaker else model.DEFAULT_SPEAKER
        self.speed = speed
        self.sentence_pause = sentence_pause
        self.tts: Any = model.load_model(checkpoint or None, cuda)

    def voices(self) -> List[str]:
        return list(self.model.SPEAKERS)

    def stream(self, text: str, voice: str = '',
               speed: Optional[float] = None) -> Tuple[AudioFormat, Iterator[np.ndarray]]:
        """Start speaking text; return its format and its float32 audio, a sentence at a time."""
        speaker = self.model.resolve_speaker(voice, self.speaker)
        rate = self.model.SAMPLE_RATE
        speed = self.speed if speed is None else speed

        def sentence(text: str) -> Iterator[np.ndarray]:
            audio = self.model.synthesize_pcm(self.tts, text, speaker=speaker, speed=speed)
            yield trim_silence(np.asarray(audio, dtype=np.float32), rate)

        pause = np.zeros(int(self.sentence_pause * rate), dtype=np.float32)
        audio_format = AudioFormat(samplerate=rate, channels=1, sample_format='f32')
        return audio_format, join_sentences(map(sentence, split_sentences(text)), pause)
