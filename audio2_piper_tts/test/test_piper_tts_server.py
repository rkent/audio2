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

"""Tests of piper_tts_server's helpers."""

from pathlib import Path

import pytest

pytest.importorskip('piper')
pytest.importorskip('flask')


def test_model_id_of() -> None:
    from audio2_piper_tts.piper_tts_server import model_id_of
    # rstrip('.onnx') once cut the trailing letters of names like these
    assert model_id_of(Path('/voices/en_US-amy-low.onnx')) == 'en_US-amy-low'
    assert model_id_of(Path('voices/en_US-amy-low.onnx.json')) == 'en_US-amy-low'
    assert model_id_of(Path('de_DE-thorsten-medium.onnx')) == 'de_DE-thorsten-medium'
    assert model_id_of(Path('es_MX-claude-high.onnx.json')) == 'es_MX-claude-high'
