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

"""
Tests of the WhisperLiveKit engine.

The tests of the real engine download a model, so they run only when the environment variable
AUDIO2_WLK_TEST_CACHE names the folder to keep it in (WhisperLiveKit's --model_cache_dir), and
whisper_cpp_vendor's recording jfk.wav is installed.
"""

import asyncio
from dataclasses import dataclass, field
import importlib.util
import math
import os
from pathlib import Path
from typing import Any, List, Optional

from audio2_wlk_stt.engine import segment_logprob, transcript_of
import pytest


@dataclass
class Token:
    text: str
    probability: Optional[float] = None


@dataclass
class Line:
    start: float
    end: float
    text: Optional[str]
    speaker: int = -1
    detected_language: Optional[str] = None
    tokens: List[Token] = field(default_factory=list)


def test_segment_logprob() -> None:
    assert segment_logprob(None) is None
    assert segment_logprob([Token(' a', None)]) is None
    assert segment_logprob([Token(' a', 0.5), Token(' ', None), Token(' b', 0.25)]) == (
        pytest.approx((math.log(0.5) + math.log(0.25)) / 2))
    assert math.isfinite(segment_logprob([Token('a', 0.0)]) or 0.0)


def test_transcript_of() -> None:
    lines = [Line(0.0, 1.0, None, speaker=-2),
             Line(1.0, 2.0, ' Bonjour', detected_language='fr', tokens=[Token(' Bonjour', 0.8)]),
             Line(2.0, 2.5, '  ', detected_language='en'),
             Line(2.5, 3.0, ' à tous.', detected_language='en')]
    transcript = transcript_of(lines, None)
    assert transcript.language == 'fr'
    assert transcript.text == 'Bonjour à tous.'
    assert [(s.start, s.end, s.text) for s in transcript.segments] == [
        (1.0, 2.0, 'Bonjour'), (2.5, 3.0, 'à tous.')]
    assert transcript.segments[0].avg_logprob == pytest.approx(math.log(0.8))
    assert transcript.segments[1].avg_logprob is None
    assert transcript_of(lines, 'de').language == 'de'
    assert transcript_of([], None).text == ''


def jfk() -> Optional[Path]:
    """Return the path of whisper_cpp_vendor's jfk.wav, or None if it is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('whisper_cpp_vendor')) / 'samples' / 'jfk.wav'
    except (ImportError, LookupError):
        return None
    return path if path.is_file() else None


CACHE = os.environ.get('AUDIO2_WLK_TEST_CACHE', '')
requires_engine = pytest.mark.skipif(
    not CACHE or importlib.util.find_spec('whisperlivekit') is None or jfk() is None,
    reason='set AUDIO2_WLK_TEST_CACHE, with whisperlivekit and whisper_cpp_vendor installed')


@pytest.fixture(scope='module')
def transcriber() -> Any:
    from audio2_wlk_stt.engine import WlkTranscriber
    from audio2_wlk_stt.wlk_stt_server import wlk_argv
    return WlkTranscriber(wlk_argv(model='tiny.en', model_cache_dir=CACHE))


@requires_engine
def test_transcribes_jfk(transcriber: Any) -> None:
    from audio2_wlk_stt.server import decode_audio
    audio = decode_audio(Path(str(jfk())).read_bytes())
    transcript = asyncio.run(transcriber.transcribe(audio, None, None))
    text = transcript.text.lower()
    assert 'fellow americans' in text and 'your country' in text, text
    assert transcript.segments and transcript.segments[-1].end <= 11.5
    # A second request gets a stream of its own
    again = asyncio.run(transcriber.transcribe(audio[:16000 * 3], 'en', None))
    assert 'fellow' in again.text.lower() and 'country' not in again.text.lower(), again.text
    assert again.language == 'en'


@requires_engine
def test_silence(transcriber: Any) -> None:
    import numpy as np
    transcript = asyncio.run(transcriber.transcribe(np.zeros(16000 * 2, np.float32), None, None))
    assert transcript.text == ''
