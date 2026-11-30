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

"""Tests of audio2_kitten_tts.engine, with the fake kittenml in test/fakes."""

from pathlib import Path
import sys
from typing import Any, Iterator

import numpy as np
import pytest

FAKES = str(Path(__file__).resolve().parent / 'fakes')


@pytest.fixture
def fake() -> Iterator[Any]:
    """Make the fake kittenml the one imported; return it, with its calls cleared."""
    saved = sys.modules.pop('kittenml', None)
    sys.path.insert(0, FAKES)
    try:
        import kittenml
        kittenml.CALLS.clear()
        yield kittenml
    finally:
        sys.path.remove(FAKES)
        sys.modules.pop('kittenml', None)
        if saved is not None:
            sys.modules['kittenml'] = saved


def test_split_sentences() -> None:
    from audio2_kitten_tts.engine import split_sentences
    assert split_sentences('Hello there. How are you?  Fine!') == [
        'Hello there.', 'How are you?', 'Fine!']
    assert split_sentences('One; two: three\nfour') == ['One;', 'two:', 'three', 'four']
    assert split_sentences('A decimal 3.5 is not an end') == ['A decimal 3.5 is not an end']
    assert split_sentences(' ... !! ') == []


def test_warmed_up_on_load(fake: Any) -> None:
    from audio2_kitten_tts.engine import KittenEngine
    engine = KittenEngine('KittenML/kitten-tts-2-nano')
    assert [call['text'] for call in fake.CALLS] == ['Hello.']
    assert engine.sample_rate == 24000
    assert engine.multilingual


def test_multilingual_voices(fake: Any) -> None:
    from audio2_kitten_tts.engine import KittenEngine
    engine = KittenEngine('KittenML/kitten-tts-2-nano', voice='Max')
    assert engine.voices() == ['en:Eleanor', 'en:Max', 'de:Anna', 'de:Paul']
    assert engine.voice_arguments('') == {'voice': 'Max'}
    assert engine.voice_arguments('Paul') == {'voice': 'Paul'}
    assert engine.voice_arguments('de:Paul') == {'voice': 'Paul', 'language': 'de'}
    assert engine.voice_arguments('de') == {'voice': None, 'language': 'de'}
    assert engine.voice_arguments('de:') == {'voice': None, 'language': 'de'}
    with pytest.raises(ValueError, match='no voice'):
        engine.synthesize('Hi.', voice='Nobody')


def test_legacy_model(fake: Any) -> None:
    from audio2_kitten_tts.engine import DEFAULT_SAMPLE_RATE, KittenEngine
    engine = KittenEngine('legacy-0.8', voice='Luna')
    assert engine.sample_rate == DEFAULT_SAMPLE_RATE
    assert not engine.multilingual
    assert engine.voices() == ['Luna', 'Bella']
    assert engine.voice_arguments('de:Paul') == {'voice': 'de:Paul'}, 'no languages to pick'
    assert fake.CALLS[0]['voice'] == 'Luna', 'warmed up with the default voice'


def test_sentences_with_gaps_and_speed(fake: Any) -> None:
    from audio2_kitten_tts.engine import KittenEngine, SENTENCE_GAP_S
    engine = KittenEngine('KittenML/kitten-tts-2-nano', speed=0.8)
    fake.CALLS.clear()
    pieces = list(engine.sentences('Hello there. Bye!', voice='Eleanor'))
    gap = int(SENTENCE_GAP_S * 24000)
    assert [len(piece) for piece in pieces] == [10 * len('Hello there.'), gap, 10 * len('Bye!')]
    assert not pieces[1].any()
    assert pieces[0].dtype == np.float32
    assert [call['text'] for call in fake.CALLS] == ['Hello there.', 'Bye!']
    assert {call['speed'] for call in fake.CALLS} == {0.8}, 'the default speed'
    audio = engine.synthesize('One. Two.', speed=2.0)
    assert len(audio) == 10 * 4 + gap + 10 * 4
    assert audio.max() == pytest.approx(0.5), 'the requested speed'
    assert len(engine.synthesize(' ... ')) == 0
