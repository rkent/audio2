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

"""Tests of kitten_tts_worker through the worker protocol, with the fake kittenml."""

from pathlib import Path
import struct
from typing import Any, Dict, List

import pytest

testing = pytest.importorskip('audio2_stream_tts.testing')

TEST_DIR = Path(__file__).resolve().parent
PACKAGE_DIR = TEST_DIR.parent


def run_worker(requests: List[Dict[str, Any]], args: List[str]) -> Any:
    return testing.run_worker(
        testing.python_worker('audio2_kitten_tts.kitten_tts_worker', *args), requests,
        pythonpath=[str(TEST_DIR / 'fakes'), str(PACKAGE_DIR)])


def test_sentences_sent_as_synthesized() -> None:
    run = run_worker(
        [{'op': 'synthesize', 'id': 4, 'text': 'Hello there. Bye!', 'voice': 'de:Paul'}],
        ['--speed', '2.0'])
    assert run.hello == {'protocol': 1, 'voices': ['en:Eleanor', 'en:Max', 'de:Anna', 'de:Paul']}
    assert run.formats == [{'id': 4, 'samplerate': 24000, 'channels': 1, 'sample_format': 'f32'}]
    # Each sentence as it is synthesized, with the gap between them; samples are speed / 4
    audio = run.audio_frames(4)
    assert [len(piece) // 4 for piece in audio] == [
        10 * len('Hello there.'), int(0.15 * 24000), 10 * len('Bye!')]
    assert struct.unpack('<f', audio[0][:4])[0] == pytest.approx(0.5)
    assert run.ends == [{'id': 4, 'error': None}]
    assert run.returncode == 0


def test_unknown_voice_reported() -> None:
    run = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'Hi.', 'voice': 'Nobody'},
        {'op': 'synthesize', 'id': 2, 'text': 'Hi.', 'voice': ''},
    ], ['--voice', 'Eleanor'])
    assert run.ends[0]['id'] == 1
    assert 'no voice' in run.ends[0]['error']
    assert run.ends[1] == {'id': 2, 'error': None}
