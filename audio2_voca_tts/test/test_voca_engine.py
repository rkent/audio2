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

"""Tests of audio2_voca_tts.engine with the real model; skipped where it is not installed."""

from typing import Any

from conftest import requires_model
import numpy as np
import pytest

pytestmark = requires_model


def test_matches_published_sample(engine: Any) -> None:
    """The audio is as long as tiny-voca's own (PyTorch) sample of the same text, M2-3.wav."""
    audio = engine.synthesize('Did you really think I would forget your birthday?', voice='M2')
    assert audio.dtype == np.float32
    assert len(audio) == 50176
    assert 0.1 < float(np.sqrt(np.mean(audio ** 2))) < 0.2


def test_sentence_at_a_time(engine: Any) -> None:
    audio_format, pieces = engine.stream('The robot has finished charging. It is ready to go')
    assert (audio_format.samplerate, audio_format.channels, audio_format.sample_format) == (
        24000, 1, 'f32')
    pieces = list(pieces)
    assert len(pieces) == 2
    seconds = sum(len(piece) for piece in pieces) / 24000
    assert 2.0 < seconds < 6.0
    assert all(0.1 < np.abs(piece).max() <= 0.99 for piece in pieces)


def test_voices(engine: Any) -> None:
    assert engine.voices() == ['F2', 'M2']
    assert engine.voice_index('') == 0
    assert engine.voice_index('m2') == 1
    with pytest.raises(ValueError, match='no voice'):
        engine.stream('Hello.', voice='alloy')


def test_speed(engine: Any) -> None:
    normal = len(engine.synthesize('This is a test of the speed.'))
    fast = len(engine.synthesize('This is a test of the speed.', speed=2.0))
    assert fast < 0.7 * normal
    with pytest.raises(ValueError, match='speed'):
        engine.stream('Hello.', speed=0.0)


def test_nothing_to_say(engine: Any) -> None:
    assert len(engine.synthesize('\U0001F600 ...')) == 0
    assert len(engine.synthesize('')) == 0


def test_long_sentence_is_cut(engine: Any, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(engine, 'max_tokens', 30)
    pieces = list(engine.stream('The first part is here, the second part is there, '
                                'and the third part is everywhere else.')[1])
    # Cut at the commas, and a clause still too long between words
    assert len(pieces) >= 3
    with pytest.raises(ValueError, match='too long'):
        monkeypatch.setattr(engine, 'max_tokens', 3)
        engine.synthesize('Supercalifragilistic.')


def test_sentence_pause(engine: Any, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(engine, 'sentence_pause', 0.5)
    pieces = list(engine.stream('One. Two.')[1])
    assert len(pieces) == 3
    assert len(pieces[1]) == 12000 and not pieces[1].any()
