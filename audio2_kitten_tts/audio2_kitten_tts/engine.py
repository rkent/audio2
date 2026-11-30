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

"""KittenTTS model loading and synthesis, shared by the HTTP server and the worker."""

import inspect
import logging
import re
from typing import Any, Dict, Iterator, List, Optional

import numpy as np

_LOGGER = logging.getLogger(__name__)

# Small (17M parameters per language), Apache-2.0, and much faster than real time on a CPU
DEFAULT_MODEL = 'KittenML/kitten-tts-2-nano'
# Rate of every KittenTTS model; the legacy (0.8) models do not say
DEFAULT_SAMPLE_RATE = 24000
# Silence between sentences, as KittenTTS puts between the chunks of a long text
SENTENCE_GAP_S = 0.15

# A sentence ends at . ! ? ; or : followed by white space, or at a line break
_SENTENCE_END = re.compile(r'(?<=[.!?;:])\s+|\n+')


def split_sentences(text: str) -> List[str]:
    """Split text into sentences, dropping pieces with nothing to say (only punctuation)."""
    return [piece.strip() for piece in _SENTENCE_END.split(text)
            if any(c.isalnum() for c in piece)]


class KittenEngine:
    """
    A KittenTTS model, loaded and warmed up.

    Voices are named as by the model ("Eleanor"). For models that speak several languages,
    "LANGUAGE:NAME" ("de:Paul") picks a voice of one language, and a language code alone
    ("de") its first voice; KittenTTS works out the language of a name only one language has.
    """

    def __init__(self, model: str = DEFAULT_MODEL, voice: str = '', speed: float = 1.0,
                 backend: Optional[str] = None, cache_dir: Optional[str] = None):
        # Imported here, as it is slow to import and the tests replace it
        from kittenml import KittenTTS
        _LOGGER.info('Loading KittenTTS model %s', model)
        self.tts: Any = KittenTTS(model, cache_dir=cache_dir or None, backend=backend or None)
        self.model = model
        self.sample_rate = int(getattr(self.tts, 'sample_rate', DEFAULT_SAMPLE_RATE))
        self.default_voice = voice
        self.default_speed = speed
        # Only the multilingual (KittenTTS 2) models take a language
        self.multilingual = 'language' in inspect.signature(self.tts.generate_stream).parameters
        self.languages: List[str] = list(getattr(self.tts, 'languages', []))
        # The first generation loads the text front end (several seconds); do it now
        self.synthesize('Hello.')
        _LOGGER.info('KittenTTS model %s loaded', model)

    def voices(self) -> List[str]:
        """Return the voice names, as LANGUAGE:NAME for multilingual models."""
        available = self.tts.available_voices
        if isinstance(available, dict):
            return [f'{language}:{name}' for language, names in available.items()
                    for name in names]
        return list(available)

    def voice_arguments(self, voice: str) -> Dict[str, Any]:
        """Return generate()'s voice (and language) arguments for a requested voice."""
        voice = voice or self.default_voice
        if not voice:
            return {}  # The model's default voice
        if not self.multilingual:
            return {'voice': voice}
        language, sep, name = voice.partition(':')
        if sep:
            return {'voice': name or None, 'language': language}
        if voice in self.languages:
            return {'voice': None, 'language': voice}
        return {'voice': voice}

    def sentences(self, text: str, voice: str = '',
                  speed: Optional[float] = None) -> Iterator[np.ndarray]:
        """
        Yield float32 audio (-1.0 to 1.0) as it is synthesized, a sentence at a time.

        Each sentence after the first starts with a short silence. Raises ValueError for a
        voice the model does not have.
        """
        arguments = self.voice_arguments(voice)
        arguments['speed'] = self.default_speed if speed is None else speed
        gap = np.zeros(int(SENTENCE_GAP_S * self.sample_rate), dtype=np.float32)
        first = True
        for sentence in split_sentences(text):
            for i, chunk in enumerate(self.tts.generate_stream(sentence, **arguments)):
                if not first and i == 0:
                    yield gap
                first = False
                yield np.asarray(chunk, dtype=np.float32)

    def synthesize(self, text: str, voice: str = '', speed: Optional[float] = None) -> np.ndarray:
        """Return all of text's audio, as float32 from -1.0 to 1.0."""
        pieces = list(self.sentences(text, voice, speed))
        return np.concatenate(pieces) if pieces else np.zeros(0, dtype=np.float32)
