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

"""Tests of espeak_tts_server's HTTP API, with a fake espeak and, if installed, the real one."""

import array
import io
import shutil
from typing import Any, List, Optional, Tuple
import wave

from audio2_espeak_tts.espeak import parse_wav_header, to_wav
from audio2_stream_tts_worker import AudioFormat
import pytest

flask = pytest.importorskip('flask')


class FakeEspeak:
    """Speaks each text as its characters' codes, recording what it was asked."""

    program = '/usr/bin/fake-espeak'

    def __init__(self) -> None:
        self.requests: List[Any] = []

    def voices(self) -> List[str]:
        return ['en', 'fr']

    def synthesize(self, text: str, voice: str = '',
                   speed: Optional[int] = None) -> Tuple[AudioFormat, bytes]:
        if voice.startswith('-'):
            raise ValueError(f'invalid espeak voice {voice}')
        if voice == 'bad':
            raise RuntimeError('espeak-ng failed with code 1')
        self.requests.append((text, voice, speed))
        audio = array.array('h', [ord(c) for c in text]).tobytes()  # The host is little-endian
        return AudioFormat(samplerate=22050, channels=1, sample_format='s16'), audio


@pytest.fixture
def espeak() -> FakeEspeak:
    return FakeEspeak()


@pytest.fixture
def client(espeak: FakeEspeak) -> Any:
    from audio2_espeak_tts.espeak_tts_server import create_app
    return create_app(espeak).test_client()


def read_wav(data: bytes) -> Tuple[Tuple[int, int, int], List[int]]:
    with wave.open(io.BytesIO(data)) as wav:
        params = (wav.getframerate(), wav.getnchannels(), wav.getsampwidth())
        frames = array.array('h', wav.readframes(wav.getnframes()))
    return params, list(frames)


def test_to_wav() -> None:
    audio_format = AudioFormat(samplerate=16000, channels=2, sample_format='s16')
    audio = array.array('h', [1, -1, 2, -2]).tobytes()
    wav = to_wav(audio_format, audio)
    assert read_wav(wav) == ((16000, 2, 2), [1, -1, 2, -2])
    parsed = parse_wav_header(wav)
    assert parsed is not None
    assert parsed[0].data_size == len(audio)
    assert wav[parsed[1]:] == audio
    float_wav = to_wav(AudioFormat(samplerate=8000, channels=1, sample_format='f32'), b'\0' * 8)
    parsed = parse_wav_header(float_wav)
    assert parsed is not None
    assert parsed[0].audio_format.sample_format == 'f32'


def test_synthesize_returns_wav(client: Any, espeak: FakeEspeak) -> None:
    reply = client.post('/', json={'text': ' Hi ', 'voice': 'fr', 'speed': 140.5})
    assert reply.status_code == 200
    assert reply.mimetype == 'audio/wav'
    assert read_wav(reply.data) == ((22050, 1, 2), [ord('H'), ord('i')])
    assert espeak.requests == [('Hi', 'fr', 140)]


def test_openai_input_and_defaults(client: Any, espeak: FakeEspeak) -> None:
    assert client.post('/', json={'input': 'Hi', 'voice': None, 'speed': None}).status_code == 200
    assert espeak.requests == [('Hi', '', None)]


def test_bad_requests(client: Any) -> None:
    assert client.post('/', json={'text': '  '}).status_code == 400
    assert client.post('/', data='not json').status_code == 400
    assert client.post('/', json=['a list']).status_code == 400
    assert client.post('/', json={'text': 'Hi', 'speed': 'fast'}).status_code == 400
    assert client.post('/', json={'text': 'Hi', 'speed': 0}).status_code == 400
    reply = client.post('/', json={'text': 'Hi', 'voice': '--help'})
    assert reply.status_code == 400
    assert 'invalid espeak voice' in reply.get_json()['error']
    reply = client.post('/', json={'text': 'Hi', 'voice': 'bad'})
    assert reply.status_code == 500
    assert 'failed' in reply.get_json()['error']


def test_voices_and_health(client: Any) -> None:
    assert client.get('/voices').get_json() == {'voices': ['en', 'fr']}
    assert client.get('/health').get_json() == {
        'status': 'ok', 'engine': 'espeak', 'program': '/usr/bin/fake-espeak'}


@pytest.mark.skipif(not (shutil.which('espeak-ng') or shutil.which('espeak')),
                    reason='espeak is not installed')
def test_real_espeak() -> None:
    from audio2_espeak_tts.espeak import Espeak
    from audio2_espeak_tts.espeak_tts_server import create_app
    espeak = Espeak()
    assert 'en' in espeak.voices() or 'en-us' in espeak.voices()
    client = create_app(espeak).test_client()
    reply = client.post('/', json={'text': 'hello from the test', 'voice': 'en'})
    assert reply.status_code == 200
    (samplerate, channels, width), frames = read_wav(reply.data)
    assert (channels, width) == (1, 2)
    assert len(frames) > samplerate // 2, 'about a second of speech'
    assert client.post('/', json={'text': 'Hi', 'voice': 'xyzzy'}).status_code == 500
