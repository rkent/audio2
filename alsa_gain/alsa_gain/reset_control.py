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

"""
Replace an ALSA user control, such as one made by a softvol PCM, and save the state.

A softvol PCM creates its control on the sound card the first time the PCM is
opened, and the control then stays on the card, with its old name and range, after
the ALSA configuration changes. The boot-time ``alsactl restore`` also brings back
any control saved in /var/lib/alsa/asound.state. This script:

1. removes the control from the card,
2. opens the PCM given with --pcm, so softvol creates the control again from the
   current ALSA configuration, and
3. runs ``alsactl store`` (through sudo if not root), so that the next boot
   restores the new state.

Stop anything that uses the PCM first: ALSA removes the control even while the
PCM is open, but the running program then keeps using the removed control, not
the new one.

The script needs only Python and libasound, not ROS, so it can also be run
directly on a host without ROS:
``python3 alsa_gain/alsa_gain/reset_control.py <card> <control> --pcm <pcm>``.
In a container, the store step is skipped, because the boot-time restore reads
the host's state file: run ``sudo alsactl store`` on the host instead.
"""

import argparse
import ctypes
import errno
import os
import shutil
import subprocess
import sys

SND_CTL_ELEM_IFACE_MIXER = 2
SND_PCM_STREAM_PLAYBACK = 0
SND_PCM_STREAM_CAPTURE = 1

_lib = None


def libasound():
    """Load libasound on first use."""
    global _lib
    if _lib is None:
        _lib = ctypes.CDLL('libasound.so.2')
        _lib.snd_strerror.restype = ctypes.c_char_p
    return _lib


def strerror(err: int) -> str:
    """Describe a negative ALSA error code."""
    return libasound().snd_strerror(err).decode()


def remove_control(card: str, name: str) -> tuple[list[str], list[str]]:
    """
    Remove the control and its softvol-suffixed variants from the card.

    softvol names its control <name>, or adds ' Capture Volume' or
    ' Playback Volume' to it. Return the names removed, and errors for names
    that exist but could not be removed.
    """
    lib = libasound()
    ctl = ctypes.c_void_p()
    err = lib.snd_ctl_open(ctypes.byref(ctl), f'hw:CARD={card}'.encode(), 0)
    if err < 0:
        sys.exit(f"Cannot open card '{card}': {strerror(err)}")
    eid = ctypes.c_void_p()
    lib.snd_ctl_elem_id_malloc(ctypes.byref(eid))
    lib.snd_ctl_elem_id_set_interface(eid, SND_CTL_ELEM_IFACE_MIXER)
    removed = []
    errors = []
    for full in (name, f'{name} Capture Volume', f'{name} Playback Volume'):
        lib.snd_ctl_elem_id_set_name(eid, full.encode())
        err = lib.snd_ctl_elem_remove(ctl, eid)
        if err == 0:
            removed.append(full)
        elif err != -errno.ENOENT:
            errors.append(f"'{full}': {strerror(err)}")
    lib.snd_ctl_elem_id_free(eid)
    lib.snd_ctl_close(ctl)
    return removed, errors


def open_pcm(pcm_name: str, playback: bool) -> None:
    """Open and close the PCM, which makes a softvol PCM create its control."""
    lib = libasound()
    stream = SND_PCM_STREAM_PLAYBACK if playback else SND_PCM_STREAM_CAPTURE
    pcm = ctypes.c_void_p()
    err = lib.snd_pcm_open(ctypes.byref(pcm), pcm_name.encode(), stream, 0)
    if err < 0:
        sys.exit(f"Cannot open PCM '{pcm_name}': {strerror(err)}")
    lib.snd_pcm_close(pcm)


def in_container() -> bool:
    """Tell whether this runs in a Docker or Podman container."""
    return os.path.exists('/.dockerenv') or os.path.exists('/run/.containerenv')


def store_state() -> bool:
    """Save the ALSA state with alsactl store; return whether it succeeded."""
    alsactl = shutil.which('alsactl') or '/usr/sbin/alsactl'
    command = [alsactl, 'store']
    if os.geteuid() != 0:
        command = ['sudo'] + command
    print(f"Saving ALSA state: {' '.join(command)}")
    try:
        result = subprocess.run(command, check=False)
    except FileNotFoundError as e:
        print(f'Cannot save ALSA state: {e}', file=sys.stderr)
        return False
    if result.returncode != 0:
        print('Saving ALSA state failed', file=sys.stderr)
        return False
    return True


def main(args=None) -> None:
    """Remove the control, create it again from the PCM, and save the state."""
    parser = argparse.ArgumentParser(
        description='Replace an ALSA user control, such as one made by a softvol '
                    'PCM, and save the ALSA state.')
    parser.add_argument('card', help='sound card name, e.g. sndrpigooglevoi')
    parser.add_argument('control', help='control name, e.g. ros_mike_softvol_ctl')
    parser.add_argument('--pcm',
                        help='PCM to open after removing the control, so that it '
                             'creates the control again, e.g. ros_mike; without '
                             'it, the control is only removed')
    parser.add_argument('--playback', action='store_true',
                        help='open the PCM for playback (default: capture)')
    parser.add_argument('--no-store', action='store_true',
                        help='do not save the ALSA state with alsactl store')
    opts = parser.parse_args(args)

    removed, errors = remove_control(opts.card, opts.control)
    for name in removed:
        print(f"Removed control '{name}' from card '{opts.card}'")
    if errors:
        sys.exit('Cannot remove control ' + '; '.join(errors) +
                 '.')
    if not removed:
        print(f"No control '{opts.control}' on card '{opts.card}' to remove")

    if opts.pcm:
        open_pcm(opts.pcm, opts.playback)
        kind = 'playback' if opts.playback else 'capture'
        print(f"Opened PCM '{opts.pcm}' for {kind} to create its control. Its gain "
              'starts at the softvol default: set it again if needed.')

    if opts.no_store:
        return
    if in_container():
        print('In a container: not saving the ALSA state, because the boot-time '
              "restore reads the host's state file. Run 'sudo alsactl store' on the "
              'host to save it now; a clean host shutdown also saves it.')
        return
    if not store_state():
        sys.exit(1)


if __name__ == '__main__':
    main()
