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

"""Tests of voca_tts_worker through the worker protocol, with the real model."""

from pathlib import Path
from typing import Any, Dict, List

from conftest import requires_model
import pytest

testing = pytest.importorskip('audio2_stream_tts.testing')
pytestmark = requires_model

PACKAGE_DIR = Path(__file__).resolve().parent.parent


def run_worker(requests: List[Dict[str, Any]], args: List[str]) -> Any:
    return testing.run_worker(
        testing.python_worker('audio2_voca_tts.voca_tts_worker', *args), requests,
        pythonpath=[str(PACKAGE_DIR)])


def test_sentences_sent_as_synthesized() -> None:
    run = run_worker([
        {'op': 'synthesize', 'id': 4, 'text': 'Hello there. Goodbye!', 'voice': 'm2'},
        {'op': 'synthesize', 'id': 5, 'text': 'Hi.', 'voice': 'Nobody'},
        {'op': 'synthesize', 'id': 6, 'text': 'Hi.', 'voice': ''},
    ], ['--voice', 'M2', '--threads', '2'])
    assert run.hello == {'protocol': 1, 'voices': ['F2', 'M2']}
    assert run.formats[0] == {'id': 4, 'samplerate': 24000, 'channels': 1,
                              'sample_format': 'f32'}
    # One audio frame or more per sentence
    assert len(run.audio_frames(4)) >= 2
    assert len(run.audio(4)) // 4 > 24000
    assert run.ends[0] == {'id': 4, 'error': None}
    assert run.ends[1]['id'] == 5
    assert 'no voice' in run.ends[1]['error']
    assert run.ends[2] == {'id': 6, 'error': None}
    assert run.returncode == 0


def test_missing_model_reported(tmp_path: Path) -> None:
    run = run_worker([], ['--model-dir', str(tmp_path)])
    assert 'error' in run.hello
