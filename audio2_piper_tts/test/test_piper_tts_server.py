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
import io
import types
from typing import Any, Dict, Iterator, List, Optional
import wave

import pytest

pytest.importorskip('piper')
pytest.importorskip('flask')


class FakeEngine:
    """Has voices joe (the default) and amy; speaks each sentence as one sample per character."""

    def __init__(self) -> None:
        self.voice_configs = {'en_US-joe-medium': {'audio': 'joe'}, 'en_US-amy-low': None}
        self.loads: List[str] = []
        self.downloads: List[Any] = []
        self.syn_configs: List[Any] = []

    def voices(self) -> List[str]:
        return sorted(self.voice_configs)

    def voice_config(self, voice: str) -> Optional[Dict[str, Any]]:
        return self.voice_configs.get(voice)

    def download_voice(self, voice: str, force_redownload: bool = False) -> None:
        self.downloads.append((voice, force_redownload))

    def load(self, voice: str = '') -> Any:
        voice = voice or 'en_US-joe-medium'
        if voice not in self.voice_configs:
            raise ValueError(f'piper voice {voice} is not installed')
        self.loads.append(voice)
        config = types.SimpleNamespace(
            sample_rate=16000 if voice == 'en_US-amy-low' else 22050, num_speakers=1,
            speaker_id_map={}, length_scale=1.0, noise_scale=0.667, noise_w_scale=0.8)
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
    with wave.open(io.BytesIO(data)) as wav:
        return wav.getframerate(), list(array.array('h', wav.readframes(wav.getnframes())))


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


def test_sentence_silence_in_whole_samples(engine: FakeEngine) -> None:
    # 22050 * 0.0001 is 2.205 samples: two whole samples, not 4.41 bytes
    client = make_client(engine, sentence_silence=0.0001)
    rate, samples = read_wav(client.post('/', json={'text': 'Hi.Yo'}).data)
    assert rate == 22050
    assert samples == [ord('H'), ord('i'), 0, 0, ord('Y'), ord('o')]


def test_unknown_voice_falls_back_to_default(engine: FakeEngine) -> None:
    client = make_client(engine)
    reply = client.post('/', json={'text': 'Hi', 'voice': 'missing'})
    assert reply.status_code == 200
    assert engine.loads == ['en_US-joe-medium']


def test_voices_and_downloads(engine: FakeEngine) -> None:
    client = make_client(engine)
    assert client.get('/voices').get_json() == {'en_US-joe-medium': {'audio': 'joe'}}
    assert client.get('/download?voice=en_US-joe-medium').get_json() == {'audio': 'joe'}
    assert client.post('/download', json={'voice': 'en_US-amy-low',
                                          'force_redownload': True}).get_json() == {}
    assert engine.downloads == [('en_US-joe-medium', False), ('en_US-amy-low', True)]
