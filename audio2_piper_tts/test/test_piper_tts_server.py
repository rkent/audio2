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

"""Tests of piper_tts_server's HTTP API, with a fake engine."""

import array
import types
from typing import Any, Iterator, List

from audio2_stream_tts import testing
import pytest

pytest.importorskip('piper')
pytest.importorskip('flask')


class FakeEngine:
    """
    Has voices joe (the default), amy, and two (with two speakers).

    Speaks each sentence as one sample per character. stream() is PiperEngine's own.
    """

    def __init__(self) -> None:
        import piper
        from audio2_piper_tts.engine import PiperEngine
        self.piper = piper
        self.stream = types.MethodType(PiperEngine.stream, self)
        self.rates = {'en_US-joe-medium': 22050, 'en_US-amy-low': 16000,
                      'en_US-two-medium': 22050}
        self.loads: List[str] = []
        self.syn_configs: List[Any] = []

    def voices(self) -> List[str]:
        return sorted(self.rates)

    def load(self, voice: str = '') -> Any:
        voice = voice or 'en_US-joe-medium'
        if voice not in self.rates:
            raise ValueError(f'piper voice {voice} is not installed')
        self.loads.append(voice)
        speakers = {'ann': 0, 'bob': 1} if voice == 'en_US-two-medium' else {}
        config = types.SimpleNamespace(
            sample_rate=self.rates[voice], num_speakers=max(1, len(speakers)),
            speaker_id_map=speakers, length_scale=1.0, noise_scale=0.667, noise_w_scale=0.8)
        return types.SimpleNamespace(name=voice, config=config)

    def sentences(self, voice: Any, text: str, syn_config: Any = None) -> Iterator[bytes]:
        self.syn_configs.append(syn_config)
        for sentence in text.split('.'):
            if sentence:
                yield array.array('h', [ord(c) for c in sentence]).tobytes()


@pytest.fixture
def engine() -> FakeEngine:
    return FakeEngine()


def make_client(engine: FakeEngine, **settings: Any) -> Any:
    from audio2_piper_tts.piper_tts_server import create_app
    return create_app(engine, **settings).test_client()


def read_wav(data: bytes) -> Any:
    (rate, _, _), samples = testing.read_wav(data)
    return rate, samples


def test_synthesize(engine: FakeEngine) -> None:
    client = make_client(engine, length_scale=1.5)
    reply = client.post('/', json={'text': ' Hi.Yo ', 'voice': 'en_US-amy-low',
                                   'noise_scale': 0.5})
    assert reply.status_code == 200
    assert read_wav(reply.data) == (16000, [ord(c) for c in 'HiYo'])
    syn_config = engine.syn_configs[0]
    # The request's setting, then the server's, then the voice's
    assert (syn_config.noise_scale, syn_config.length_scale, syn_config.noise_w_scale) == (
        0.5, 1.5, 0.8)
    assert syn_config.speaker_id is None, 'one speaker'


def test_speed_scales_length_once(engine: FakeEngine) -> None:
    client = make_client(engine)
    reply = client.post('/', json={'text': 'Hi', 'length_scale': 1.5, 'speed': 2})
    assert reply.status_code == 200
    assert engine.syn_configs[0].length_scale == 0.75


def test_sentence_silence_in_whole_samples(engine: FakeEngine) -> None:
    # 22050 * 0.0001 is 2.205 samples: two whole samples, not 4.41 bytes
    client = make_client(engine, sentence_silence=0.0001)
    rate, samples = read_wav(client.post('/', json={'text': 'Hi.Yo'}).data)
    assert rate == 22050
    assert samples == [ord('H'), ord('i'), 0, 0, ord('Y'), ord('o')]


def test_speakers(engine: FakeEngine) -> None:
    client = make_client(engine, speaker=1)

    def speaker_id(**fields: Any) -> Any:
        reply = client.post('/', json={'text': 'Hi', 'voice': 'en_US-two-medium', **fields})
        return engine.syn_configs[-1].speaker_id if reply.status_code == 200 else (
            reply.status_code, reply.get_json()['error'])

    assert speaker_id() == 1, "the server's default"
    assert speaker_id(speaker='ann') == 0
    assert speaker_id(speaker_id=0) == 0
    assert speaker_id(speaker='carl') == (400, "unknown speaker 'carl'; the voice has ann, bob")
    assert speaker_id(speaker_id=2) == (400, 'speaker_id must be from 0 to 1')
    assert speaker_id(speaker_id='x') == (400, 'speaker_id must be a whole number')


def test_errors(engine: FakeEngine) -> None:
    client = make_client(engine)
    reply = client.post('/', json={'text': 'Hi', 'voice': 'missing'})
    assert reply.status_code == 400, 'an unknown voice is an error, not the default voice'
    assert 'not installed' in reply.get_json()['error']
    reply = client.post('/', json={'text': 'Hi', 'noise_scale': 'loud'})
    assert (reply.status_code, reply.get_json()['error']) == (400, 'noise_scale must be a number')


def test_routes(engine: FakeEngine) -> None:
    client = make_client(engine)
    assert client.get('/voices').get_json() == {
        'voices': ['en_US-amy-low', 'en_US-joe-medium', 'en_US-two-medium']}
    assert client.get('/health').get_json() == {'status': 'ok', 'engine': 'piper'}
    assert client.get('/download?voice=en_US-amy-low').status_code == 404
    assert client.get('/all-voices').status_code == 404
