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
Tests of kitten_tts_server, with the fake kittenml.

The HTTP API itself is audio2_stream_tts.server's, tested in audio2_stream.
"""

from pathlib import Path
import sys
from typing import Any, Iterator

import pytest

pytest.importorskip('flask')
testing = pytest.importorskip('audio2_stream_tts.testing')

FAKES = str(Path(__file__).resolve().parent / 'fakes')


@pytest.fixture
def client() -> Iterator[Any]:
    """Return a test client of the server, with an engine using the fake kittenml."""
    saved = sys.modules.pop('kittenml', None)
    sys.path.insert(0, FAKES)
    try:
        from audio2_kitten_tts.engine import KittenEngine
        from audio2_kitten_tts.kitten_tts_server import create_app
        yield create_app(KittenEngine('KittenML/kitten-tts-2-nano')).test_client()
    finally:
        sys.path.remove(FAKES)
        sys.modules.pop('kittenml', None)
        if saved is not None:
            sys.modules['kittenml'] = saved


def test_speaks_as_wav(client: Any) -> None:
    reply = client.post('/', json={'text': 'Hi. Yo!', 'voice': 'de:Paul', 'speed': 2.0})
    assert reply.status_code == 200
    (rate, channels, width), samples = testing.read_wav(reply.data)
    assert (rate, channels, width) == (24000, 1, 2)
    # Two sentences of 10 samples per character, of value speed / 4, and the gap between them
    assert len(samples) == 10 * len('Hi.') + int(0.15 * 24000) + 10 * len('Yo!')
    assert samples[0] == int(0.5 * 32767)


def test_unknown_voice(client: Any) -> None:
    reply = client.post('/', json={'text': 'Hi.', 'voice': 'Nobody'})
    assert reply.status_code == 400
    assert 'no voice' in reply.get_json()['error']


def test_voices_and_health(client: Any) -> None:
    assert client.get('/voices').get_json() == {
        'voices': ['en:Eleanor', 'en:Max', 'de:Anna', 'de:Paul']}
    assert client.get('/health').get_json() == {
        'status': 'ok', 'engine': 'kitten-tts', 'model': 'KittenML/kitten-tts-2-nano'}
