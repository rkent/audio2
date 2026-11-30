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
A stand-in for kittenml, for tests that need no model.

A model whose id contains "legacy" behaves like a KittenTTS 0.8 model (one language, a list of
voices, no sample_rate); any other, like a KittenTTS 2 nano model. Either "speaks" each text as
10 samples per character, of value speed / 4. Every generate_stream call is recorded in CALLS.
"""

from typing import Any, Dict, Iterator, List, Optional

import numpy as np

CALLS: List[Dict[str, Any]] = []
MULTILINGUAL_VOICES = {'en': ['Eleanor', 'Max'], 'de': ['Anna', 'Paul']}
LEGACY_VOICES = ['Luna', 'Bella']


def _speak(text: str, speed: float) -> np.ndarray:
    return np.full(10 * len(text), speed / 4, dtype=np.float32)


class _Multilingual:

    sample_rate = 24000
    languages = list(MULTILINGUAL_VOICES)
    available_voices = MULTILINGUAL_VOICES

    def generate_stream(self, text: str, voice: Optional[str] = None,
                        language: Optional[str] = None, speed: float = 1.0) -> Iterator[Any]:
        CALLS.append({'text': text, 'voice': voice, 'language': language, 'speed': speed})
        languages = [language] if language else self.languages
        if language and language not in self.languages:
            raise ValueError(f'does not speak {language!r}')
        if voice is not None and not any(voice in self.available_voices[lang]
                                         for lang in languages):
            raise ValueError(f'no voice {voice!r}')
        yield _speak(text, speed)


class _Legacy:

    available_voices = LEGACY_VOICES

    def generate_stream(self, text: str, voice: str = 'expr-voice-5-m', speed: float = 1.0,
                        clean_text: bool = False) -> Iterator[Any]:
        CALLS.append({'text': text, 'voice': voice, 'speed': speed})
        if voice not in self.available_voices:
            raise ValueError(f'Voice {voice} not available')
        yield _speak(text, speed)


def KittenTTS(model_name: str = 'KittenML/kitten-tts-nano-0.8', cache_dir: Optional[str] = None,
              backend: Optional[str] = None) -> Any:  # noqa: N802 - named as in kittenml
    return _Legacy() if 'legacy' in model_name else _Multilingual()
