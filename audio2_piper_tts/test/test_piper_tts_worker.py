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

"""Tests of piper_tts_worker, with a fake in place of the piper module."""

from pathlib import Path
import sys
from typing import Any, Dict, List

from audio2_stream_tts import testing
import pytest

PACKAGE_DIR = Path(__file__).resolve().parent.parent

# Runs the worker with the piper module replaced by a fake, so no voice models are needed.
# A voice's sample rate is in its .onnx file; it "speaks" each sentence (split at '.') as one
# sample per character, of the character's code. Loads and downloads are logged to stderr.
FAKE_WORKER = """
import sys, types
from dataclasses import dataclass
from pathlib import Path

@dataclass
class Chunk:
    audio_int16_bytes: bytes

class Config:
    def __init__(self, sample_rate):
        self.sample_rate = sample_rate

class PiperVoice:
    def __init__(self, sample_rate):
        self.config = Config(sample_rate)
    @staticmethod
    def load(path, use_cuda=False):
        print('loading', Path(path).name, 'cuda' if use_cuda else 'cpu', file=sys.stderr)
        return PiperVoice(int(Path(path).read_text()))
    def synthesize(self, text):
        for sentence in text.split('.'):
            if sentence:
                yield Chunk(b''.join(ord(c).to_bytes(2, 'little') for c in sentence))

def download_voice(voice, download_dir, force_redownload=False):
    print('downloading', voice, file=sys.stderr)
    (Path(download_dir) / (voice + '.onnx')).write_text('24000')

piper = types.ModuleType('piper')
piper.PiperVoice = PiperVoice
download = types.ModuleType('piper.download_voices')
download.download_voice = download_voice
piper.download_voices = download
sys.modules['piper'] = piper
sys.modules['piper.download_voices'] = download
from audio2_piper_tts.piper_tts_worker import main
main(sys.argv[1:])
"""


def run_worker(requests: List[Dict[str, Any]], args: List[str],
               cwd: Path) -> testing.WorkerRun:
    return testing.run_worker([sys.executable, '-c', FAKE_WORKER, *args], requests,
                              pythonpath=[str(PACKAGE_DIR)], cwd=str(cwd))


def samples(text: str) -> bytes:
    return b''.join(ord(c).to_bytes(2, 'little') for c in text)


@pytest.fixture
def workdir(tmp_path: Path) -> Path:
    """Return a working directory with voices in .cache/piper_tts/ (the default) and other/."""
    (tmp_path / '.cache' / 'piper_tts').mkdir(parents=True)
    (tmp_path / '.cache' / 'piper_tts' / 'en_US-joe-medium.onnx').write_text('22050')
    (tmp_path / 'other').mkdir()
    (tmp_path / 'other' / 'en_US-amy-low.onnx').write_text('16000')
    return tmp_path


def test_sentences_streamed_with_default_voice(workdir: Path) -> None:
    run = run_worker([{'op': 'synthesize', 'id': 5, 'text': 'Hi there.Bye'}], [], workdir)
    assert run.hello == {'protocol': 1, 'voices': ['en_US-joe-medium']}
    assert run.formats == [{'id': 5, 'samplerate': 22050, 'channels': 1, 'sample_format': 's16'}]
    assert run.audio_frames(5) == [samples('Hi there'), samples('Bye')]
    assert run.ends == [{'id': 5, 'error': None}]
    assert 'loading en_US-joe-medium.onnx cpu' in run.log, 'the default voice is loaded at start'


def test_voices_loaded_once_and_errors(workdir: Path) -> None:
    run = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'a', 'voice': 'en_US-amy-low'},
        {'op': 'synthesize', 'id': 2, 'text': 'b', 'voice': 'en_US-amy-low'},
        {'op': 'synthesize', 'id': 3, 'text': 'c', 'voice': 'missing'},
        {'op': 'synthesize', 'id': 4, 'text': 'd',
         'voice': '../.cache/piper_tts/en_US-joe-medium'},
    ], ['--data-dir', '.cache/piper_tts', '--data-dir', 'other', '--cuda'], workdir)
    assert run.hello['voices'] == ['en_US-amy-low', 'en_US-joe-medium']
    assert [(f['id'], f['samplerate']) for f in run.formats] == [(1, 16000), (2, 16000)]
    assert [end['error'] is None for end in run.ends] == [True, True, False, False]
    assert 'not installed' in run.ends[2]['error']
    assert 'invalid piper voice' in run.ends[3]['error']
    assert run.log.count('loading en_US-amy-low.onnx cuda') == 1


def test_download(workdir: Path) -> None:
    run = run_worker(
        [{'op': 'synthesize', 'id': 1, 'text': 'x', 'voice': 'de_DE-new-medium'}],
        ['--download'], workdir)
    assert run.ends == [{'id': 1, 'error': None}]
    assert run.formats[0]['samplerate'] == 24000
    assert 'downloading de_DE-new-medium' in run.log
    # Into the default data folder
    assert (workdir / '.cache' / 'piper_tts' / 'de_DE-new-medium.onnx').exists()


def test_download_dir(workdir: Path) -> None:
    run = run_worker(
        [{'op': 'synthesize', 'id': 1, 'text': 'x', 'voice': 'de_DE-new-medium'},
         {'op': 'synthesize', 'id': 2, 'text': 'y', 'voice': 'en_US-joe-medium'}],
        ['--download', '--data-dir', '.cache/piper_tts', '--download-dir', 'downloads'], workdir)
    assert run.ends == [{'id': 1, 'error': None}, {'id': 2, 'error': None}]
    assert (workdir / 'downloads' / 'de_DE-new-medium.onnx').exists()
    assert not (workdir / '.cache' / 'piper_tts' / 'de_DE-new-medium.onnx').exists()
    assert 'downloading en_US-joe-medium' not in run.log, 'the data folder is still searched'
