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

"""Tests of tiny_tts_server.engine with the real model; skipped where TinyTTS cannot run."""

import importlib.util
from pathlib import Path
from typing import Any

import pytest

# TinyTTS's run-time dependencies, installed with pip rather than declared in package.xml
TINY_TTS_DEPENDENCIES = ['torch', 'g2p_en', 'transformers', 'numba', 'soundfile',
                         'huggingface_hub']
_missing = [name for name in TINY_TTS_DEPENDENCIES if importlib.util.find_spec(name) is None]

# Checked without importing them, which is slow; a module-level skip would also stop pytest
# collecting the other test files
pytestmark = pytest.mark.skipif(bool(_missing), reason=f'not installed: {", ".join(_missing)}')


@pytest.fixture(scope='module')
def engine() -> Any:
    from tiny_tts_server import engine
    if engine.vendored_checkpoint() is None:
        pytest.skip('tiny_tts_vendor is not installed')
    return engine


@pytest.fixture(scope='module')
def model(engine: Any) -> Any:
    return engine.load_model()


def test_vendored_checkpoint_fits_the_model(engine: Any, model: Any) -> None:
    # load_model checks this too, and would have raised
    engine.check_checkpoint(model, engine.vendored_checkpoint())


def test_mismatched_checkpoint_rejected(engine: Any, model: Any, tmp_path: Path) -> None:
    import torch
    checkpoint = torch.load(engine.vendored_checkpoint(), map_location='cpu')
    key = next(iter(checkpoint['model']))
    checkpoint['model'][key] = torch.zeros(3, 3)
    bad = tmp_path / 'bad.pth'
    torch.save(checkpoint, bad)
    with pytest.raises(ValueError, match='does not fit'):
        engine.check_checkpoint(model, str(bad))


def test_speaks(engine: Any, model: Any) -> None:
    samples = engine.synthesize_pcm(model, 'The robot has finished charging.')
    # About three seconds of speech; noise from a mismatched checkpoint is much shorter
    assert 2.0 < len(samples) / engine.SAMPLE_RATE < 4.5
    assert samples.dtype.name == 'float32'
    assert abs(samples).max() > 0.1
