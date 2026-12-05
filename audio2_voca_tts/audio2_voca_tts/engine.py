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
The tiny-voca engine, shared by the HTTP server and the worker.

tiny-voca's own Python code needs torch. This runs its ONNX export with ONNX Runtime instead,
and converts text to phoneme ids with dizione, its phonemizer, which needs only NumPy. Both, and
the model's files, are installed by tiny_voca_vendor.
"""

import json
import logging
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional, Tuple

from audio2_stream_tts.audio import join_sentences
from audio2_stream_tts_worker import AudioFormat
from audio2_voca_tts.text import finished, sentences, shorter
import numpy as np

_LOGGER = logging.getLogger(__name__)

# The loudest sample of an utterance; the model can peak a little above 1.0
PEAK = 0.99
# tiny-voca reads up to max_tokens phoneme ids at once; it leaves this many spare
TOKEN_MARGIN = 12


def vendored_model_dir() -> Optional[Path]:
    """Return the folder of the model installed by tiny_voca_vendor, if any."""
    from ament_index_python.packages import get_package_share_directory
    from ament_index_python.packages import PackageNotFoundError
    try:
        share_dir = get_package_share_directory('tiny_voca_vendor')
    except PackageNotFoundError:
        return None
    model_dir = Path(share_dir) / 'model'
    return model_dir if (model_dir / 'config.json').is_file() else None


def limit_peak(audio: np.ndarray, peak: float = PEAK) -> np.ndarray:
    """Return audio scaled down as a whole if its loudest sample is above peak."""
    loudest = float(np.abs(audio).max()) if len(audio) else 0.0
    return audio * np.float32(peak / loudest) if loudest > peak else audio


class VocaEngine:
    """
    The tiny-voca model, loaded once.

    Voices are the model's (F2, female, and M2, male), in any case. Text is read a sentence at
    a time, as tiny-voca reads it: each sentence is one call of the model, or several if it is
    too long for one, and is sent as soon as it is synthesized, scaled down if it peaks above
    PEAK. The model puts its own silence around each sentence, so sentence_pause, the silence
    added between them, is 0 by default.
    """

    def __init__(self, model_dir: str = '', voice: str = '', speed: float = 1.0,
                 pitch_shift: float = 0.0, pitch_range: float = 1.0,
                 sentence_pause: float = 0.0, threads: int = 0):
        # Imported here, as the worker imports this module before it may write to stdout
        import onnxruntime
        from dizione.engine import Phonemizer
        import dizione.symbols

        directory = Path(model_dir) if model_dir else vendored_model_dir()
        if directory is None:
            raise FileNotFoundError(
                'tiny_voca_vendor is not installed, and no model folder was given')
        self.model_dir = directory
        config_text = (directory / 'config.json').read_text(encoding='utf-8')
        config: Dict[str, Any] = json.loads(config_text)
        if config['vocab'] != dizione.symbols.SYMBOL_TO_ID:
            raise ValueError(f'The phoneme ids of the model in {directory} are not those of the '
                             'installed dizione')
        version = config['phonemizer']['version']
        if version != dizione.VERSION:
            raise ValueError(f'The model in {directory} needs version {version} of dizione, '
                             f'not {dizione.VERSION}')

        self.voice_names: List[str] = list(config['voices'])
        self.sample_rate = int(config['sample_rate'])
        self.max_tokens = int(config['model']['max_tokens']) - TOKEN_MARGIN
        self.max_frames = int(config['model']['max_frames'])
        self.default_voice = self.voice_index(voice) if voice else 0
        self.check_speed(speed)
        self.speed = speed
        self.pitch_shift = pitch_shift
        self.pitch_range = pitch_range
        self.sentence_pause = sentence_pause

        _LOGGER.info('Loading tiny-voca from %s', directory)
        self.tokenize = dizione.symbols.tokenize
        self.phonemizer = Phonemizer(directory / 'phonemizer')
        options = onnxruntime.SessionOptions()
        if threads > 0:
            options.intra_op_num_threads = threads
        self.session = onnxruntime.InferenceSession(
            str(directory / config['onnx']['file']), options,
            providers=['CPUExecutionProvider'])
        _LOGGER.info('tiny-voca loaded')

    def voices(self) -> List[str]:
        return list(self.voice_names)

    def voice_index(self, voice: str) -> int:
        """Return the model's number for voice (any case), or the default voice's for ''."""
        if not voice:
            return self.default_voice
        for index, name in enumerate(self.voice_names):
            if name.lower() == voice.lower():
                return index
        raise ValueError(f"tiny-voca has no voice '{voice}' (it has "
                         f"{', '.join(self.voice_names)})")

    @staticmethod
    def check_speed(speed: float) -> None:
        if not speed > 0:
            raise ValueError(f'speed must be above 0, not {speed}')

    def phonemize(self, text: str) -> Any:
        """Return text's phonemes (a dizione Phonemized), or None if it has none to say."""
        pieces = self.phonemizer.pieces(text)
        try:
            return self.tokenize(pieces)
        except ValueError:  # dizione's "the text has nothing to pronounce"
            return None

    def run(self, phones: Any, voice: int, speed: float) -> Tuple[np.ndarray, int]:
        """Run the model once; return its audio and its length in frames."""
        def one(value: float) -> np.ndarray:
            return np.array([value], dtype=np.float32)

        audio, durations = self.session.run(None, {
            'tokens': np.array([phones.ids], dtype=np.int64),
            'stress': np.array([phones.stress], dtype=np.int64),
            'voice': np.array([voice], dtype=np.int64),
            'speed': one(speed),
            'pitch_shift': one(self.pitch_shift),
            'pitch_range': one(self.pitch_range),
        })
        audio = np.asarray(audio[0], dtype=np.float32)
        if not np.isfinite(audio).all():
            raise RuntimeError('tiny-voca produced audio that is not finite')
        return audio, int(np.sum(durations))

    def utterances(self, text: str, voice: int, speed: float) -> Iterator[np.ndarray]:
        """
        Yield the audio of a sentence, an utterance at a time.

        A sentence that is too long for one call of the model (max_tokens phonemes, or
        max_frames frames) is cut after commas, then between words, as tiny-voca does.
        """
        phones = self.phonemize(text)
        if phones is None:
            _LOGGER.debug('Nothing to say in: %s', text)
            return
        if len(phones) <= self.max_tokens:
            audio, frames = self.run(phones, voice, speed)
            if frames <= self.max_frames:
                yield limit_peak(audio)
                return
        pieces = shorter(text)
        if not pieces:
            raise ValueError(f'One word is too long to speak: {text[:40]!r}')
        for piece in pieces:
            yield from self.utterances(piece, voice, speed)

    def stream(self, text: str, voice: str = '',
               speed: Optional[float] = None) -> Tuple[AudioFormat, Iterator[np.ndarray]]:
        """Start speaking text; return its format and its float32 audio, a sentence at a time."""
        voice_index = self.voice_index(voice)
        speed = self.speed if speed is None else speed
        self.check_speed(speed)
        pause = np.zeros(int(self.sentence_pause * self.sample_rate), dtype=np.float32)
        audio = join_sentences((self.utterances(sentence, voice_index, speed)
                                for sentence in sentences(finished(text))), pause)
        if not len(pause):
            audio = (piece for piece in audio if len(piece))
        audio_format = AudioFormat(samplerate=self.sample_rate, channels=1, sample_format='f32')
        return audio_format, audio

    def synthesize(self, text: str, voice: str = '', speed: Optional[float] = None) -> np.ndarray:
        """Return all of text's audio, as float32 from -1.0 to 1.0."""
        pieces = list(self.stream(text, voice, speed)[1])
        return np.concatenate(pieces) if pieces else np.zeros(0, dtype=np.float32)
