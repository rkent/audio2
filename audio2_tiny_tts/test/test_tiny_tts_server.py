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
Tests of tiny_tts_server, with the fake model of test_tiny_tts_worker.

The HTTP API itself is audio2_stream_tts.server's, tested in audio2_stream.
"""

import sys
from typing import Any

from audio2_stream_tts.testing import read_wav
import pytest

pytest.importorskip('flask')


@pytest.fixture
def client(monkeypatch: pytest.MonkeyPatch) -> Any:
    import audio2_tiny_tts
    from test_tiny_tts_worker import FAKE_MODEL
    namespace: dict = {}
    exec(FAKE_MODEL, namespace)  # noqa: S102 - the fake model, from the tests
    monkeypatch.setitem(sys.modules, 'audio2_tiny_tts.model', namespace['fake'])
    monkeypatch.setattr(audio2_tiny_tts, 'model', namespace['fake'], raising=False)
    from audio2_tiny_tts.engine import TinyEngine
    from audio2_tiny_tts.tiny_tts_server import create_app
    return create_app(TinyEngine(speaker='FEMALE', sentence_pause=0.1)).test_client()


def test_speaks_with_voice_or_speaker(client: Any) -> None:
    from test_tiny_tts_worker import spoken
    for body in [{'input': 'One. Two.', 'voice': 'female'},
                 {'text': 'One. Two.', 'speaker': 'FEMALE'},
                 {'text': 'One. Two.', 'voice': 'alloy'}]:  # Unknown: the default, FEMALE
        reply = client.post('/', json=body)
        assert reply.status_code == 200, body
        (rate, channels, width), samples = read_wav(reply.data)
        assert (rate, channels, width) == (44100, 1, 2)
        assert len(samples) == spoken('One.') + int(0.1 * 44100) + spoken('Two.')


def test_engine_error(client: Any) -> None:
    reply = client.post('/', json={'text': 'Hi.', 'voice': 'MALE'})
    assert reply.status_code == 400, 'the fake raises ValueError for MALE'
    assert 'expected the FEMALE speaker' in reply.get_json()['error']


def test_speakers_voices_and_health(client: Any) -> None:
    assert client.get('/speakers').get_json() == {'speakers': ['MALE', 'FEMALE']}
    assert client.get('/voices').get_json() == {'voices': ['MALE', 'FEMALE']}
    assert client.get('/health').get_json() == {'status': 'ok', 'engine': 'tiny-tts'}
