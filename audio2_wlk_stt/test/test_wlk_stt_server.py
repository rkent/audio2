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

"""Tests of the HTTP API of wlk_stt_server, with a transcriber that needs no model."""

import importlib.util
import io
import math
from typing import Any, List, Optional

from audio2_wlk_stt.server import create_app, Segment, Transcript, TranscriptionError
from audio2_wlk_stt.wlk_stt_server import wlk_argv
import numpy as np
import pytest

# A mark rather than importorskip: a module skipped while it is collected stops the whole
# session, the linters' tests too
MISSING = [name for name in ('fastapi', 'httpx', 'soundfile')
           if importlib.util.find_spec(name) is None]
requires_fastapi = pytest.mark.skipif(bool(MISSING), reason=f'not installed: {MISSING}')


class FakeTranscriber:
    """Hears "hello there" in any audio, and keeps what it was asked."""

    model = 'fake'

    def __init__(self) -> None:
        self.calls: List[Any] = []
        self.error: Optional[Exception] = None

    async def transcribe(self, audio: Any, language: Optional[str],
                         prompt: Optional[str]) -> Transcript:
        self.calls.append((audio, language, prompt))
        if self.error:
            raise self.error
        return Transcript([Segment(0.0, 0.5, ' hello', math.log(0.9)),
                           Segment(0.5, 1.0, 'there.', None)],
                          language or 'en')


def wav(samples: Any, rate: int = 16000, form: str = 'WAV') -> bytes:
    import soundfile
    buffer = io.BytesIO()
    soundfile.write(buffer, samples, rate, format=form, subtype='PCM_16')
    return buffer.getvalue()


@pytest.fixture
def transcriber() -> FakeTranscriber:
    return FakeTranscriber()


@pytest.fixture
def client(transcriber: FakeTranscriber) -> Any:
    from fastapi.testclient import TestClient
    return TestClient(create_app(transcriber, info={'model': 'fake'}))


def post(client: Any, audio: bytes, **fields: str) -> Any:
    return client.post('/v1/audio/transcriptions',
                       files={'file': ('speech.wav', audio, 'audio/wav')}, data=fields)


@requires_fastapi
def test_json_is_the_default(client: Any, transcriber: FakeTranscriber) -> None:
    reply = post(client, wav(np.zeros(16000)), model='whisper-1')
    assert reply.status_code == 200
    assert reply.json() == {'text': 'hello there.'}
    audio, language, prompt = transcriber.calls[0]
    assert audio.dtype == np.float32 and len(audio) == 16000
    assert (language, prompt) == (None, None)


@requires_fastapi
def test_verbose_json(client: Any, transcriber: FakeTranscriber) -> None:
    reply = post(client, wav(np.zeros(8000)), response_format='verbose_json',
                 language='DE', prompt='Hallo')
    body = reply.json()
    assert (body['task'], body['language'], body['duration'], body['text']) == (
        'transcribe', 'de', 0.5, 'hello there.')
    assert body['segments'] == [
        {'id': 0, 'start': 0.0, 'end': 0.5, 'text': ' hello', 'avg_logprob': math.log(0.9)},
        {'id': 1, 'start': 0.5, 'end': 1.0, 'text': 'there.'}]
    assert transcriber.calls[0][1:] == ('de', 'Hallo')


@requires_fastapi
def test_language_auto_is_detected(client: Any, transcriber: FakeTranscriber) -> None:
    post(client, wav(np.zeros(1600)), language='auto')
    assert transcriber.calls[0][1] is None


@requires_fastapi
def test_text(client: Any) -> None:
    reply = post(client, wav(np.zeros(1600)), response_format='text')
    assert reply.status_code == 200
    assert reply.text == 'hello there.'


@requires_fastapi
def test_stereo_and_other_rates_become_16_khz_mono(client: Any,
                                                   transcriber: FakeTranscriber) -> None:
    pytest.importorskip('librosa')
    stereo = np.zeros((44100, 2))
    stereo[:, 0] = 0.5
    assert post(client, wav(stereo, 44100, 'FLAC')).status_code == 200
    audio = transcriber.calls[0][0]
    assert abs(len(audio) - 16000) <= 1
    assert abs(float(np.median(audio)) - 0.25) < 0.01


@requires_fastapi
def test_bad_requests(client: Any) -> None:
    reply = post(client, wav(np.zeros(1600)), response_format='srt')
    assert reply.status_code == 400
    assert reply.json()['error']['type'] == 'invalid_request_error'
    reply = post(client, b'not a sound file')
    assert reply.status_code == 400
    assert 'could not be read' in reply.json()['error']['message']
    assert post(client, b'').status_code == 400
    assert client.post('/v1/audio/transcriptions', data={'model': 'x'}).status_code == 422


@requires_fastapi
def test_transcriber_errors(client: Any, transcriber: FakeTranscriber) -> None:
    transcriber.error = ValueError('no prompt for this backend')
    reply = post(client, wav(np.zeros(1600)))
    assert reply.status_code == 400
    assert reply.json()['error']['message'] == 'no prompt for this backend'
    transcriber.error = TranscriptionError('too busy', 503)
    reply = post(client, wav(np.zeros(1600)))
    assert reply.status_code == 503
    assert reply.json()['error'] == {'message': 'too busy', 'type': 'server_error'}
    transcriber.error = RuntimeError('broken')
    assert post(client, wav(np.zeros(1600))).status_code == 500


@requires_fastapi
def test_models_and_health(client: Any) -> None:
    assert client.get('/v1/models').json()['data'][0]['id'] == 'fake'
    assert client.get('/health').json() == {'status': 'ok', 'engine': 'wlk', 'model': 'fake'}


def test_wlk_argv() -> None:
    assert wlk_argv() == []
    assert wlk_argv(model='tiny.en', language='en', backend='faster-whisper',
                    backend_policy='localagreement', model_cache_dir='/m',
                    extra_args=['--no-vac', '']) == [
        '--model', 'tiny.en', '--lan', 'en', '--backend', 'faster-whisper',
        '--backend-policy', 'localagreement', '--model_cache_dir', '/m', '--no-vac']
