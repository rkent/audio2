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
Tests of audio2_kitten_tts.engine with the real default model.

Skipped where kittenml is not installed, or the model cannot be downloaded.
"""

import importlib.util
from typing import Any

import pytest

pytestmark = pytest.mark.skipif(importlib.util.find_spec('kittenml') is None,
                                reason='kittenml is not installed')


@pytest.fixture(scope='module')
def engine() -> Any:
    from audio2_kitten_tts.engine import KittenEngine
    try:
        return KittenEngine()
    except OSError as error:  # Includes the network errors of a failed download
        pytest.skip(f'cannot load the model: {error}')


def test_speaks(engine: Any) -> None:
    pieces = list(engine.sentences('The robot has finished charging. It is ready to go.'))
    assert len(pieces) == 3, 'two sentences and the gap between them'
    seconds = sum(len(piece) for piece in pieces) / engine.sample_rate
    assert 2.0 < seconds < 8.0
    assert max(abs(piece).max() for piece in pieces) > 0.1


def test_voices_and_languages(engine: Any) -> None:
    voices = engine.voices()
    assert 'en:Eleanor' in voices
    assert any(voice.startswith('de:') for voice in voices)
    german = engine.synthesize('Guten Morgen.', voice='de')
    assert len(german) / engine.sample_rate > 0.5
    with pytest.raises(ValueError):
        engine.synthesize('Hello.', voice='Nobody')
