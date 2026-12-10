# Copyright 2021 Open Source Robotics Foundation, Inc.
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

from pathlib import Path

from ament_mypy.main import main
import pytest

# ament_mypy's default configuration, with WhisperLiveKit and torch left unanalyzed (see the file)
CONFIG = Path(__file__).parent / 'mypy.ini'


@pytest.mark.linter
@pytest.mark.mypy
def test_mypy() -> None:
    rc = main(argv=['--config', str(CONFIG)])
    assert rc == 0, 'Found type errors'
