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

"""Tests of the mixer device names MixerThread takes, with a fake ALSA."""

from alsa_gain import mixer_thread
from alsa_gain.mixer_thread import mixer_devices, MixerThread
import alsaaudio
import pytest

# A sound card PCH, as ALSA has it: mixer devices, and PCM devices (which no mixer opens)
MIXER_DEVICES = {
    'default': ['Master', 'Capture'],
    'hw:CARD=PCH': ['Master', 'Speaker', 'Capture'],
    'hw:0': ['Master', 'Speaker', 'Capture'],
}


class Log:
    """A logger that keeps what it is given."""

    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda message: self.lines.append((level, message))


class OpenedMixer(Exception):
    """Raised by the fake Mixer: the device got as far as being opened."""


@pytest.fixture
def fake_alsa(monkeypatch):
    def mixers(device='default'):
        if device not in MIXER_DEVICES:
            raise alsaaudio.ALSAAudioError(f'No such file or directory [{device}]')
        return MIXER_DEVICES[device]

    def mixer(control, device='default'):
        raise OpenedMixer(device)

    monkeypatch.setattr(mixer_thread.aa, 'mixers', mixers)
    monkeypatch.setattr(mixer_thread.aa, 'cards', lambda: ['PCH'])
    monkeypatch.setattr(mixer_thread.aa, 'Mixer', mixer)


@pytest.mark.parametrize('device', ['default', 'hw:CARD=PCH', 'hw:0'])
def test_mixer_devices_are_opened(fake_alsa, device):
    # hw:CARD=PCH and hw:0 are not PCM names, but are what a mixer opens
    with pytest.raises(OpenedMixer):
        MixerThread('Master', device, log=Log()).register_mixer('Master', device)


def test_pcm_device_is_refused_with_mixer_devices_suggested(fake_alsa):
    log = Log()
    thread = MixerThread('Master', 'hw:CARD=PCH,DEV=0', log=log)
    assert not thread.register_mixer('Master', 'hw:CARD=PCH,DEV=0')
    assert any(level == 'warning' and 'hw:CARD=PCH,DEV=0' in message
               for level, message in log.lines)
    assert ('info', 'Mixer devices: default, hw:CARD=PCH') in log.lines


def test_mixer_devices(fake_alsa):
    assert mixer_devices() == ['default', 'hw:CARD=PCH']
