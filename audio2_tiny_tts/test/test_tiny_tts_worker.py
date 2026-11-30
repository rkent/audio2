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

"""Tests of tiny_tts_worker and the engine, with a fake in place of the TinyTTS model."""

from pathlib import Path
import struct
import sys
from typing import Any, Dict, List

from audio2_stream_tts import testing
from audio2_tiny_tts.engine import EDGE_MARGIN_S, trim_silence
import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parent.parent

# Stands in for audio2_tiny_tts.model, so torch is not needed. It "speaks" 10 samples of 0.5
# per character of the sentence, between LEAD samples of silence before and TRAIL after, as
# TinyTTS does, and only with the FEMALE speaker.
LEAD = 1000
TRAIL = 2000
FAKE_MODEL = """
import types
import numpy as np
fake = types.ModuleType('audio2_tiny_tts.model')
fake.SAMPLE_RATE = 44100
fake.SPEAKERS = ['MALE', 'FEMALE']
fake.DEFAULT_SPEAKER = 'MALE'
def resolve_speaker(name, default='MALE'):
    return name.upper() if name.upper() in fake.SPEAKERS else default
def load_model(checkpoint, cuda):
    print('loading the model')  # must go to stderr, not the protocol
    return 'model'
def synthesize_pcm(model, text, speaker='MALE', speed=1.0):
    if speaker != 'FEMALE':
        raise ValueError('expected the FEMALE speaker, not ' + speaker)
    return np.concatenate([np.zeros(LEAD), np.full(10 * len(text), 0.5), np.zeros(TRAIL)])
fake.resolve_speaker = resolve_speaker
fake.load_model = load_model
fake.synthesize_pcm = synthesize_pcm
""".replace('LEAD', str(LEAD)).replace('TRAIL', str(TRAIL))

FAKE_WORKER = FAKE_MODEL + """
import sys
import audio2_tiny_tts
sys.modules['audio2_tiny_tts.model'] = fake
audio2_tiny_tts.model = fake
from audio2_tiny_tts.tiny_tts_worker import main
main(sys.argv[1:])
"""


def run_worker(requests: List[Dict[str, Any]], args: List[str]) -> testing.WorkerRun:
    return testing.run_worker([sys.executable, '-c', FAKE_WORKER, *args], requests,
                              pythonpath=[str(PACKAGE_DIR)])


def spoken(text: str) -> int:
    """Return the samples of one sentence from the fake, after trimming."""
    margin = int(EDGE_MARGIN_S * 44100)
    return min(LEAD, margin) + 10 * len(text) + min(TRAIL, margin)


def test_trim_silence() -> None:
    rate = 1000
    margin = int(EDGE_MARGIN_S * rate)
    speech = np.concatenate([np.full(5, 0.3), np.full(3, -0.001), np.full(5, -0.3)])
    padded = np.concatenate([np.zeros(200), speech, np.zeros(500)])
    trimmed = trim_silence(padded, rate)
    # Quiet samples inside the speech stay; the margin is kept on each side
    assert len(trimmed) == margin + len(speech) + margin
    assert np.array_equal(trimmed[margin:margin + len(speech)], speech)
    # Silence shorter than the margin is kept whole, and none is added where there was none
    assert len(trim_silence(np.concatenate([np.zeros(10), speech]), rate)) == 10 + len(speech)
    assert len(trim_silence(np.zeros(100), rate)) == 0


def test_sentences_sent_as_synthesized() -> None:
    run = run_worker(
        [{'op': 'synthesize', 'id': 1, 'text': 'Hello there. How are you?', 'voice': 'female'}],
        ['--speed', '1.2', '--sentence-pause', '0.1'])
    assert run.hello == {'protocol': 1, 'voices': ['MALE', 'FEMALE']}
    assert run.formats == [{'id': 1, 'samplerate': 44100, 'channels': 1, 'sample_format': 'f32'}]
    # Each sentence trimmed to the margin around its speech, with the pause between them
    pause = int(0.1 * 44100)
    audio = run.audio_frames(1)
    assert [len(piece) // 4 for piece in audio] == [
        spoken('Hello there.'), pause, spoken('How are you?')]
    assert struct.unpack(f'<{pause}f', audio[1]) == (0.0,) * pause
    assert run.ends == [{'id': 1, 'error': None}]
    assert 'loading the model' in run.log


def test_default_speaker_and_errors() -> None:
    # Without a voice the --speaker option applies; with MALE, the fake raises
    run = run_worker([
        {'op': 'synthesize', 'id': 1, 'text': 'Speak.', 'voice': ''},
        {'op': 'synthesize', 'id': 2, 'text': 'Speak.', 'voice': 'male'},
    ], ['--speaker', 'FEMALE'])
    assert run.ends[0] == {'id': 1, 'error': None}
    assert run.ends[1]['id'] == 2
    assert 'expected the FEMALE speaker' in run.ends[1]['error']
