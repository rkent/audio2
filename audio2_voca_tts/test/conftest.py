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

"""Fixtures of the tests that need the real model, which tiny_voca_vendor installs."""

import importlib.util
from typing import Any

import pytest


def model_available() -> bool:
    """Return whether the model, dizione and ONNX Runtime are all installed."""
    if any(importlib.util.find_spec(name) is None
           for name in ('onnxruntime', 'dizione', 'ament_index_python')):
        return False
    from audio2_voca_tts.engine import vendored_model_dir
    return vendored_model_dir() is not None


requires_model = pytest.mark.skipif(not model_available(),
                                    reason='tiny_voca_vendor or onnxruntime is not installed')


@pytest.fixture(scope='session')
def engine() -> Any:
    """Return the engine, with the model tiny_voca_vendor installs."""
    from audio2_voca_tts.engine import VocaEngine
    return VocaEngine()
