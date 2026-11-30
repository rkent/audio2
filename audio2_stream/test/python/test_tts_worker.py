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

"""Tests of audio2_stream_tts.worker and audio2_stream_tts.testing, with a fake worker."""

from pathlib import Path
import struct
import sys

from audio2_stream_tts.testing import run_worker
import pytest

# A worker whose engine speaks each sentence's characters as samples, with a pause (a zero
# sample) between sentences. Its option --fail-start makes the engine fail to start.
FAKE_WORKER = """
import argparse, logging, struct, sys
from audio2_stream_tts.audio import join_sentences
from audio2_stream_tts.text import split_sentences
from audio2_stream_tts.worker import run_worker
from audio2_stream_tts_worker import AudioFormat

class Engine:
    def __init__(self, options):
        if options.fail_start:
            raise RuntimeError('no model')
        logging.getLogger('httpx2').info('HTTP Request: quiet')
        logging.getLogger('fake').info('engine started')
    def voices(self):
        return ['a', 'b']
    def stream(self, text, voice='', speed=None):
        if voice not in ('', 'a', 'b'):
            raise ValueError(f'no voice {voice!r}')
        rate = 8000 if voice == 'b' else 16000
        sentences = ([struct.pack(f'<{len(s)}h', *map(ord, s))] for s in split_sentences(text))
        return AudioFormat(samplerate=rate), join_sentences(sentences, b'\\0\\0')

parser = argparse.ArgumentParser()
parser.add_argument('--fail-start', action='store_true')
run_worker('fake_worker', parser, Engine)
"""


@pytest.fixture
def worker(tmp_path: Path) -> str:
    path = tmp_path / 'fake_worker.py'
    path.write_text(FAKE_WORKER)
    return str(path)


def samples(text: str) -> bytes:
    return struct.pack(f'<{len(text)}h', *map(ord, text))


def test_requests_served(worker: str) -> None:
    run = run_worker([sys.executable, worker], [
        {'op': 'synthesize', 'id': 7, 'text': 'Hi. Yo!', 'voice': ''},
        {'op': 'synthesize', 'id': 8, 'text': 'Ok.', 'voice': 'b'},
        {'op': 'synthesize', 'id': 9, 'text': 'No.', 'voice': 'z'},
    ])
    assert run.hello == {'protocol': 1, 'voices': ['a', 'b']}
    assert run.formats == [
        {'id': 7, 'samplerate': 16000, 'channels': 1, 'sample_format': 's16'},
        {'id': 8, 'samplerate': 8000, 'channels': 1, 'sample_format': 's16'}]
    assert run.audio_frames(7) == [samples('Hi.'), b'\0\0', samples('Yo!')]
    assert run.audio(8) == samples('Ok.')
    assert run.ends[:2] == [{'id': 7, 'error': None}, {'id': 8, 'error': None}]
    assert run.ends[2]['id'] == 9
    assert "no voice 'z'" in run.ends[2]['error']
    assert run.returncode == 0
    assert 'fake_worker: engine started' in run.log, 'logged to stderr with its name'
    assert 'HTTP Request' not in run.log, 'HTTP client logging is quieted'


def test_failed_start_reported(worker: str) -> None:
    run = run_worker([sys.executable, worker, '--fail-start'], [
        {'op': 'synthesize', 'id': 1, 'text': 'Hi.'}])
    assert run.hello == {'protocol': 1, 'error': 'no model'}
    assert len(run.frames) == 1
    assert run.returncode == 1
