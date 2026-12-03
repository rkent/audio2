# Copyright (c) 2026 R. Kent James <kent@caspia.com>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""
Tests of espeak_tts_server, with the fake espeak of test_espeak_tts_worker and the real one.

The HTTP API itself is audio2_stream_tts.server's, tested in audio2_stream.
"""

from pathlib import Path
import shutil
import sys
from typing import Any

from audio2_espeak_tts.engine import EspeakEngine
from audio2_stream_tts.testing import read_wav
import pytest

pytest.importorskip('flask')


@pytest.fixture
def fake_espeak(tmp_path: Path) -> str:
    from test_espeak_tts_worker import FAKE_ESPEAK
    path = tmp_path / 'fake-espeak'
    path.write_text(FAKE_ESPEAK.format(python=sys.executable))
    path.chmod(0o755)
    return str(path)


@pytest.fixture
def client(fake_espeak: str) -> Any:
    from audio2_espeak_tts.espeak_tts_server import create_app
    return create_app(EspeakEngine(fake_espeak)).test_client()


def test_speaks_as_wav_with_true_sizes(client: Any) -> None:
    # espeak writes placeholder sizes to a pipe; the reply's WAV has the true ones
    reply = client.post('/', json={'text': 'Hi there'})
    assert reply.status_code == 200
    assert read_wav(reply.data) == ((22050, 1, 2), [ord(c) for c in 'Hi there'])


def test_espeak_errors(client: Any) -> None:
    reply = client.post('/', json={'text': 'Hi', 'voice': '--help'})
    assert reply.status_code == 400
    assert 'invalid espeak voice' in reply.get_json()['error']
    reply = client.post('/', json={'text': 'Hi', 'voice': 'bad'})
    assert reply.status_code == 500, 'espeak fails, as it does for an unknown voice'
    assert 'failed with code 1' in reply.get_json()['error']


def test_health(client: Any, fake_espeak: str) -> None:
    assert client.get('/health').get_json() == {
        'status': 'ok', 'engine': 'espeak', 'program': fake_espeak}


@pytest.mark.skipif(not (shutil.which('espeak-ng') or shutil.which('espeak')),
                    reason='espeak is not installed')
def test_real_espeak() -> None:
    from audio2_espeak_tts.espeak_tts_server import create_app
    client = create_app(EspeakEngine()).test_client()
    voices = client.get('/voices').get_json()['voices']
    assert 'en' in voices or 'en-us' in voices
    reply = client.post('/', json={'text': 'hello from the test', 'voice': 'en', 'speed': 200})
    assert reply.status_code == 200
    (samplerate, channels, width), samples = read_wav(reply.data)
    assert (channels, width) == (1, 2)
    assert len(samples) > samplerate // 2, 'about a second of speech'
    assert client.post('/', json={'text': 'Hi', 'voice': 'xyzzy'}).status_code == 500
