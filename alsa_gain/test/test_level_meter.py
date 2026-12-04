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

"""Tests of level_meter's level calculations, without sound hardware."""

import math

from alsa_gain.level_meter import bar, channel_levels, FULL_SCALE, PeakHold

import pytest

MAX = FULL_SCALE - 1


def sine(amplitude: float, frames: int = 4800, period: int = 48) -> list[int]:
    return [round(amplitude * MAX * math.sin(2 * math.pi * i / period)) for i in range(frames)]


def interleave(*channels):
    return [v for frame in zip(*channels) for v in frame]


def test_full_scale_sine():
    (peak, rms), = channel_levels(sine(1.0), 1)
    assert peak == pytest.approx(0.0, abs=0.01)
    assert rms == pytest.approx(-3.01, abs=0.01)


def test_half_scale_sine():
    (peak, rms), = channel_levels(sine(0.5), 1)
    assert peak == pytest.approx(-6.02, abs=0.01)
    assert rms == pytest.approx(-9.03, abs=0.01)


def test_channels_are_separate():
    left, right = channel_levels(interleave(sine(1.0), [0] * 4800), 2)
    assert left[0] == pytest.approx(0.0, abs=0.01)
    assert right == (-math.inf, -math.inf)


def test_most_negative_sample_is_full_scale():
    (peak, rms), = channel_levels([-FULL_SCALE] * 10, 1)
    assert peak == 0.0
    assert rms == 0.0


def test_bar():
    assert bar(-math.inf, -math.inf, -60, 10) == '----------'
    assert bar(-30, -30, -60, 10) == '####|-----'
    assert bar(-30, -6, -60, 10) == '#####---|-'
    assert bar(0, 0, -60, 10) == '#########|'


def test_peak_hold_and_clip():
    hold = PeakHold(1, hold=2.0)
    assert hold.update(0, -10.0, now=0.0) == (-10.0, False)
    assert hold.update(0, -20.0, now=1.0) == (-10.0, False)  # held
    assert hold.update(0, -20.0, now=2.5) == (-20.0, False)  # hold expired
    assert hold.update(0, 0.0, now=3.0) == (0.0, True)       # clipped
    assert hold.update(0, -30.0, now=4.0) == (0.0, True)     # clip still shown
    assert hold.update(0, -30.0, now=5.5) == (-30.0, False)
