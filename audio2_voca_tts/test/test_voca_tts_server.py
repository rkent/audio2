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
Tests of voca_tts_server, with the real model.

The HTTP API itself is audio2_stream_tts.server's, tested in audio2_stream.
"""

from typing import Any

from conftest import requires_model
import pytest

pytest.importorskip('flask')
testing = pytest.importorskip('audio2_stream_tts.testing')
pytestmark = requires_model


@pytest.fixture
def client(engine: Any) -> Any:
    from audio2_voca_tts.voca_tts_server import create_app
    return create_app(engine).test_client()


def test_speaks_as_wav(client: Any) -> None:
    reply = client.post('/', json={'text': 'Hi. Bye!', 'voice': 'M2', 'speed': 1.2})
    assert reply.status_code == 200
    (rate, channels, width), samples = testing.read_wav(reply.data)
    assert (rate, channels, width) == (24000, 1, 2)
    assert len(samples) > 12000


def test_unknown_voice(client: Any) -> None:
    reply = client.post('/', json={'text': 'Hi.', 'voice': 'alloy'})
    assert reply.status_code == 400
    assert 'no voice' in reply.get_json()['error']


def test_voices_and_health(client: Any) -> None:
    assert client.get('/voices').get_json() == {'voices': ['F2', 'M2']}
    health = client.get('/health').get_json()
    assert (health['status'], health['engine']) == ('ok', 'voca')
    assert health['model'].endswith('model')
