# Copyright 2026 R. Kent James <kent@caspia.com>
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

"""Tests of choosing the volume to set for a gain request, without sound hardware."""

from array import array

from alsa_gain.mixer_thread import volume_to_set

import pytest


def test_empty_request_leaves_volume():
    assert volume_to_set([40, 40], []) is None


def test_one_value_sets_every_channel():
    assert volume_to_set([40, 50], [60]) == [60]
    assert volume_to_set([40, 50], [40]) == [40]  # Not every channel is 40 yet


def test_one_value_already_set():
    assert volume_to_set([60, 60], [60]) is None
    assert volume_to_set([60], [60]) is None


def test_value_per_channel():
    assert volume_to_set([40, 50], [45, 55]) == [45, 55]
    assert volume_to_set([40, 50], [40, 50]) is None


def test_wrong_channel_count():
    with pytest.raises(ValueError, match='3 values, but the control has 2 channels'):
        volume_to_set([40, 50], [1, 2, 3])


def test_out_of_range():
    with pytest.raises(ValueError, match='between 0 and 100'):
        volume_to_set([40], [101])
    with pytest.raises(ValueError, match='between 0 and 100'):
        volume_to_set([40, 40], [-1, 20])
    assert volume_to_set([40, 40], [0, 100]) == [0, 100]


def test_array_request():
    # A message's int32[] field is an array.array
    assert volume_to_set([40, 40], array('i', [50])) == [50]
