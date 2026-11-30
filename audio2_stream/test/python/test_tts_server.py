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

"""Tests of audio2_stream_tts.server's HTTP API, with a fake engine."""

import struct
from typing import Any, Iterator, List, Optional, Tuple

from audio2_stream_tts.server import create_app, request_speed
from audio2_stream_tts.testing import read_wav
from audio2_stream_tts_worker import AudioFormat
import pytest

pytest.importorskip('flask')


class FakeEngine:
    """Speaks each character of the text as one sample, its code; records what it was asked."""

    def __init__(self) -> None:
        self.requests: List[Any] = []

    def voices(self) -> List[str]:
        return ['en', 'fr']

    def stream(self, text: str, voice: str = '',
               speed: Optional[float] = None) -> Tuple[AudioFormat, Iterator[bytes]]:
        if voice == 'Nobody':
            raise ValueError("no voice 'Nobody'")
        self.requests.append((text, voice, speed))

        def pieces() -> Iterator[bytes]:
            if voice == 'broken':
                raise RuntimeError('the engine failed')
            for c in text:
                yield struct.pack('<h', ord(c))
        return AudioFormat(samplerate=22050), pieces()


@pytest.fixture
def engine() -> FakeEngine:
    return FakeEngine()


@pytest.fixture
def client(engine: FakeEngine) -> Any:
    return create_app(engine, 'fake-tts', info={'model': 'fake-model'}).test_client()


def test_request_speed() -> None:
    assert request_speed({}) is None
    assert request_speed({'speed': None}) is None
    assert request_speed({'speed': '1.5'}) == 1.5
    for bad in ['fast', 0, -1, [1]]:
        with pytest.raises(ValueError, match='positive number'):
            request_speed({'speed': bad})


def test_synthesize_returns_wav(client: Any, engine: FakeEngine) -> None:
    reply = client.post('/', json={'text': ' Hi ', 'voice': 'fr', 'speed': 1.5})
    assert reply.status_code == 200
    assert reply.mimetype == 'audio/wav'
    assert read_wav(reply.data) == ((22050, 1, 2), [ord('H'), ord('i')])
    assert engine.requests == [('Hi', 'fr', 1.5)]


def test_openai_input_defaults_and_any_content_type(client: Any, engine: FakeEngine) -> None:
    assert client.post('/', json={'input': 'Hi', 'voice': None}).status_code == 200
    # Read as JSON whatever its content type, as curl -d sends it
    assert client.post('/', data='{"text": "Yo"}',
                       content_type='application/x-www-form-urlencoded').status_code == 200
    assert engine.requests == [('Hi', '', None), ('Yo', '', None)]


def test_bad_requests(client: Any) -> None:
    for body in [{'text': '  '}, ['a list'], {'text': 'Hi', 'speed': 'fast'},
                 {'text': 'Hi', 'speed': 0}, {'text': 'Hi', 'voice': 'Nobody'}]:
        reply = client.post('/', json=body)
        assert reply.status_code == 400, body
        assert reply.get_json()['error'], body
    assert client.post('/', data='not json').status_code == 400
    reply = client.post('/', json={'text': 'Hi', 'voice': 'broken'})
    assert reply.status_code == 500
    assert reply.get_json() == {'error': 'the engine failed'}


def test_voices_and_health(client: Any) -> None:
    assert client.get('/voices').get_json() == {'voices': ['en', 'fr']}
    assert client.get('/health').get_json() == {
        'status': 'ok', 'engine': 'fake-tts', 'model': 'fake-model'}


def test_custom_synthesize_voices_and_routes(engine: FakeEngine) -> None:
    def synthesize(text: str, data: Any) -> Any:
        return engine.stream(text.upper(), data.get('speaker', ''))

    app = create_app(engine, 'fake-tts', synthesize=synthesize,
                     voices=lambda: {'en': {'quality': 'high'}})

    @app.route('/extra', methods=['GET'])
    def extra() -> Any:
        return {'extra': True}

    client = app.test_client()
    reply = client.post('/', json={'text': 'hi', 'speaker': 'fr'})
    assert read_wav(reply.data)[1] == [ord('H'), ord('I')]
    assert engine.requests == [('HI', 'fr', None)]
    assert client.get('/voices').get_json() == {'en': {'quality': 'high'}}
    assert client.get('/extra').get_json() == {'extra': True}
