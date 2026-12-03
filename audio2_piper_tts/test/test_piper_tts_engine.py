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

"""Tests of audio2_piper_tts.engine, with a fake in place of the piper module."""

from email.message import Message
import json
from pathlib import Path
import sys
import types
from typing import Any, List
from urllib.error import HTTPError

from audio2_piper_tts.engine import model_id_of, PiperEngine
import pytest


class FakeVoice:
    """Speaks each sentence (split at '.') as one sample per character."""

    def __init__(self, path: Path, use_cuda: bool):
        self.path = path
        self.use_cuda = use_cuda

    def synthesize(self, text: str, syn_config: Any = None) -> Any:
        for sentence in text.split('.'):
            if sentence:
                yield types.SimpleNamespace(
                    audio_int16_bytes=b''.join(ord(c).to_bytes(2, 'little') for c in sentence),
                    syn_config=syn_config)


@pytest.fixture
def fake_piper(monkeypatch: pytest.MonkeyPatch) -> List[str]:
    """Replace the piper module for one test; return the log of loads and downloads."""
    log: List[str] = []

    def load(path: Path, use_cuda: bool = False) -> FakeVoice:
        log.append(f'load {Path(path).name}')
        return FakeVoice(Path(path), use_cuda)

    def download_voice(voice: str, download_dir: Path, force_redownload: bool = False) -> None:
        log.append(f'download {voice}')
        if 'nosuch' in voice:
            raise HTTPError(f'https://example.com/{voice}.onnx', 404, 'Not Found', Message(), None)
        (Path(download_dir) / f'{voice}.onnx').write_text('')

    piper = types.ModuleType('piper')
    piper.PiperVoice = types.SimpleNamespace(load=load)  # type: ignore[attr-defined]
    downloads = types.ModuleType('piper.download_voices')
    downloads.download_voice = download_voice  # type: ignore[attr-defined]
    piper.download_voices = downloads  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, 'piper', piper)
    monkeypatch.setitem(sys.modules, 'piper.download_voices', downloads)
    return log


@pytest.fixture
def voices(tmp_path: Path) -> Path:
    """Return a folder with en_US-joe-medium (with its config) and en_US-amy-low."""
    (tmp_path / 'en_US-joe-medium.onnx').write_text('')
    (tmp_path / 'en_US-joe-medium.onnx.json').write_text(json.dumps({'audio': 'joe'}))
    (tmp_path / 'en_US-amy-low.onnx').write_text('')
    return tmp_path


def test_model_id_of() -> None:
    # rstrip('.onnx') once cut the trailing letters of names like these
    assert model_id_of(Path('/voices/en_US-amy-low.onnx')) == 'en_US-amy-low'
    assert model_id_of(Path('voices/en_US-amy-low.onnx.json')) == 'en_US-amy-low'
    assert model_id_of(Path('de_DE-thorsten-medium.onnx')) == 'de_DE-thorsten-medium'
    assert model_id_of(Path('es_MX-claude-high.onnx.json')) == 'es_MX-claude-high'


def test_default_voice_loaded_once(fake_piper: List[str], voices: Path) -> None:
    engine = PiperEngine([str(voices)])
    assert fake_piper == ['load en_US-joe-medium.onnx'], 'the default is loaded at start'
    assert engine.load() is engine.load('en_US-joe-medium')
    assert engine.load('en_US-amy-low') is engine.load('en_US-amy-low')
    assert fake_piper == ['load en_US-joe-medium.onnx', 'load en_US-amy-low.onnx']
    assert engine.voices() == ['en_US-amy-low', 'en_US-joe-medium']


def test_voice_config(fake_piper: List[str], voices: Path) -> None:
    engine = PiperEngine([str(voices)])
    assert engine.voice_config('en_US-joe-medium') == {'audio': 'joe'}
    assert engine.voice_config('en_US-amy-low') is None, 'it has no .onnx.json'
    assert engine.voice_config('missing') is None


def test_bad_and_missing_voices(fake_piper: List[str], voices: Path) -> None:
    engine = PiperEngine([str(voices)])
    with pytest.raises(ValueError, match='invalid piper voice'):
        engine.load(f'../{voices.name}/en_US-joe-medium')
    with pytest.raises(ValueError, match='not installed'):
        engine.load('missing')
    assert engine.find_model('../en_US-joe-medium') is None
    with pytest.raises(ValueError, match='invalid piper voice'):
        engine.download_voice('../evil')


def test_missing_default_is_not_fatal(fake_piper: List[str], tmp_path: Path) -> None:
    engine = PiperEngine([str(tmp_path)])
    assert fake_piper == []
    with pytest.raises(ValueError, match='not installed'):
        engine.load()


def test_download(fake_piper: List[str], voices: Path, tmp_path: Path) -> None:
    downloads = tmp_path / 'downloads'
    engine = PiperEngine([str(voices)], download=True, download_dir=str(downloads))
    engine.load('de_DE-new-medium')
    assert 'download de_DE-new-medium' in fake_piper
    assert (downloads / 'de_DE-new-medium.onnx').exists()
    with pytest.raises(ValueError, match='there is no piper voice en_US-nosuch-medium'):
        engine.load('en_US-nosuch-medium')


def test_model_file_as_default(fake_piper: List[str], tmp_path: Path) -> None:
    model = tmp_path / 'elsewhere' / 'en_GB-alan-low.onnx'
    model.parent.mkdir()
    model.write_text('')
    engine = PiperEngine([str(tmp_path / 'voices')], voice=str(model))
    assert engine.default_voice == 'en_GB-alan-low'
    assert engine.load().path == model
    assert engine.voices() == ['en_GB-alan-low']


def test_sentences(fake_piper: List[str], voices: Path) -> None:
    engine = PiperEngine([str(voices)])
    voice = engine.load()
    assert list(engine.sentences(voice, 'Hi.Bye')) == [
        b'H\0i\0', b'B\0y\0e\0']
