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

"""Tests of the automatic choice of a mixer control, without sound hardware."""

from alsa_gain.mixer_thread import choose_control, is_auto

PLAYBACK = ['Playback Volume', 'Joined Playback Volume']
CAPTURE = ['Capture Volume', 'Joined Capture Volume']


def caps_from(table):
    """Return a volume_caps function that looks controls up in a table."""
    return lambda name: table.get(name, [])


def test_is_auto():
    assert is_auto('auto')
    assert is_auto('')
    assert not is_auto('Master')


def test_master_preferred():
    # A desktop sound card: Master wins over the other volume controls
    controls = ['Headphone', 'PCM', 'Master', 'Speaker']
    assert choose_control(controls, caps_from({})) == 'Master'


def test_speaker_without_master():
    # The Waveshare USB card: Speaker, not the Mic monitoring control
    controls = ['Mic', 'Speaker']
    table = {'Mic': PLAYBACK + CAPTURE, 'Speaker': PLAYBACK}
    assert choose_control(controls, caps_from(table)) == 'Speaker'


def test_playback_volume_before_capture_volume():
    controls = ['Line In', 'Out']
    table = {'Line In': CAPTURE, 'Out': PLAYBACK}
    assert choose_control(controls, caps_from(table)) == 'Out'


def test_capture_only_device():
    # A softvol capture control, as on ros_mike
    controls = ['ros_mike_softvol_ctl']
    table = {'ros_mike_softvol_ctl': CAPTURE}
    assert choose_control(controls, caps_from(table)) == 'ros_mike_softvol_ctl'


def test_no_volume_control():
    controls = ['Auto Gain', 'Mute']
    assert choose_control(controls, caps_from({})) is None
    assert choose_control([], caps_from({})) is None
