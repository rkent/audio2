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

"""Tests of kitten_tts_server's HTTP API, with a fake engine."""

import array
import io
from typing import Any, List, Optional
import wave

import numpy as np
import pytest

flask = pytest.importorskip('flask')


class FakeEngine:
    """Speaks each text as 100 samples of 0.5, recording what it was asked."""

    model = 'fake-model'
    sample_rate = 16000

    def __init__(self) -> None:
        self.requests: List[Any] = []

    def voices(self) -> List[str]:
        return ['en:Eleanor', 'de:Paul']

    def synthesize(self, text: str, voice: str = '', speed: Optional[float] = None) -> Any:
        if voice == 'Nobody':
            raise ValueError("no voice 'Nobody'")
        self.requests.append((text, voice, speed))
        return np.full(100, 0.5, dtype=np.float32)


@pytest.fixture
def engine() -> FakeEngine:
    return FakeEngine()


@pytest.fixture
def client(engine: FakeEngine) -> Any:
    from audio2_kitten_tts.kitten_tts_server import create_app
    return create_app(engine).test_client()


def test_synthesize_returns_wav(client: Any, engine: FakeEngine) -> None:
    reply = client.post('/', json={'text': ' Hello ', 'voice': 'de:Paul', 'speed': 1.5})
    assert reply.status_code == 200
    assert reply.mimetype == 'audio/wav'
    with wave.open(io.BytesIO(reply.data)) as wav:
        assert (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) == (16000, 1, 2)
        frames = array.array('h', wav.readframes(wav.getnframes()))  # The host is little-endian
    assert len(frames) == 100
    assert frames[0] == int(0.5 * 32767)
    assert engine.requests == [('Hello', 'de:Paul', 1.5)]


def test_openai_input_and_defaults(client: Any, engine: FakeEngine) -> None:
    assert client.post('/', json={'input': 'Hi', 'voice': None}).status_code == 200
    assert engine.requests == [('Hi', '', None)]


def test_bad_requests(client: Any) -> None:
    assert client.post('/', json={'text': '  '}).status_code == 400
    assert client.post('/', data='not json').status_code == 400
    assert client.post('/', json=['a list']).status_code == 400
    assert client.post('/', json={'text': 'Hi', 'speed': 'fast'}).status_code == 400
    reply = client.post('/', json={'text': 'Hi', 'voice': 'Nobody'})
    assert reply.status_code == 400
    assert 'no voice' in reply.get_json()['error']


def test_voices_and_health(client: Any) -> None:
    assert client.get('/voices').get_json() == {'voices': ['en:Eleanor', 'de:Paul']}
    assert client.get('/health').get_json() == {
        'status': 'ok', 'engine': 'kitten-tts', 'model': 'fake-model'}
