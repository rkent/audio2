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

"""Test configuration for alsa_gain: tests that need ALSA run only on Linux."""

import sys

# These import alsaaudio (pyalsaaudio), which only exists on Linux
collect_ignore = [] if sys.platform.startswith('linux') else [
    'test_choose_control.py', 'test_mixer_device.py', 'test_volume_to_set.py']
