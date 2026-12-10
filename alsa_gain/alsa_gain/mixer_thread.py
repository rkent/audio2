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

# Run alsa mixer polling in a separate thread

import json
import logging
import os
import selectors
import threading

import alsaaudio as aa

# Used when MixerThread is not given a logger, such as the node's
logger = logging.getLogger(__name__)

# Control names that ask for the control to be found automatically
AUTO_CONTROLS = ('auto', '')

# Usual names of a device's main volume control, most preferred first
PREFERRED_CONTROLS = ('Master', 'Speaker', 'PCM', 'Headphone', 'Capture')


def is_auto(control: str) -> bool:
    """Tell whether a control name asks for the control to be found automatically."""
    return control in AUTO_CONTROLS


def choose_control(controls: list[str], volume_caps) -> str | None:
    """
    Choose the main volume control from a device's controls.

    The first control in PREFERRED_CONTROLS that the device has wins. Otherwise, the first
    control with a playback volume, then the first with any volume, in the device's order.

    volume_caps(name) returns the control's volume capabilities, as
    alsaaudio.Mixer.volumecap() does (e.g. ['Playback Volume', 'Joined Playback Volume']).
    Return None if no control has a volume.
    """
    for name in PREFERRED_CONTROLS:
        if name in controls:
            return name
    caps = {name: volume_caps(name) for name in controls}
    for name in controls:
        if any(cap in ('Volume', 'Playback Volume') for cap in caps[name]):
            return name
    for name in controls:
        if caps[name]:
            return name
    return None


def volume_to_set(current: list[int], requested) -> list[int] | None:
    """
    Choose the volume to set for a request, or None if the request changes nothing.

    current is the control's volume, a percentage per channel. requested is the request's:
    empty to leave the volume alone, one value for every channel, or a value per channel.
    Raise ValueError for any other number of values, or a value outside 0 to 100.
    """
    requested = [int(value) for value in requested]
    if not requested:
        return None
    if any(value < 0 or value > 100 for value in requested):
        raise ValueError(f'volume {requested} is not between 0 and 100 percent')
    if len(requested) == 1:
        return None if all(value == requested[0] for value in current) else requested
    if len(requested) != len(current):
        raise ValueError(
            f'volume {requested} has {len(requested)} values, but the control has '
            f'{len(current)} channels')
    return None if requested == current else requested


def alsa_volume_caps(device: str):
    """Return a volume_caps function for choose_control that asks ALSA about the device."""
    def volume_caps(name: str) -> list[str]:
        try:
            return aa.Mixer(control=name, device=device).volumecap()
        except aa.ALSAAudioError:
            return []
    return volume_caps


class MixerThread:

    def __init__(self, control, device, publish_guard=None, log=None):
        """
        Watch and set an ALSA mixer control in a thread.

        control is the control's name, or 'auto' (or empty) to choose the device's main
        volume control with choose_control once the thread runs; the control property then
        gives the name chosen.

        log is the logger to use, such as a ROS node's; Python's logging module if it is None.
        Messages are formatted before they are logged, as a ROS logger requires.
        """
        self.log = log if log is not None else logger
        self.mixer = None
        self.sel = selectors.DefaultSelector()
        self.lock = threading.Lock()
        self._volume = None
        self._muted = None
        self.publish_guard = publish_guard
        self._control = control
        self.device = device
        self.read_fd, self.write_fd = os.pipe()
        self.shutdown_event = threading.Event()
        self.mute_warned = False
        self._failed = False

    @property
    def control(self) -> str:
        """Name of the control: the one chosen once an automatic choice is made. Thread-safe."""
        with self.lock:
            return self._control

    @property
    def ready(self) -> bool:
        """Tell whether the mixer is open and its volume and mute state read. Thread-safe."""
        with self.lock:
            return self.mixer is not None and self._volume is not None

    @property
    def failed(self) -> bool:
        """Tell whether the mixer could not be opened, so it never will be. Thread-safe."""
        with self.lock:
            return self._failed

    @property
    def volume(self) -> list[int]:
        """Get current volume percentage in a thread-safe manner."""
        with self.lock:
            return self._volume

    @volume.setter
    def volume(self, value):
        """
        Thread-safe setter for volume, typically used on main thread.

        value can be an int, which sets all channels to that volume,
        or a list of ints for per-channel volume.
        """
        if self.mixer and value is not None:
            message = {'command': 'set_volume', 'volume': value}
            os.write(self.write_fd, (json.dumps(message) + '\n').encode('utf-8'))
        else:
            self.log.warning('Mixer object is not initialized; cannot set volume.')

    @property
    def muted(self) -> bool:
        """Thread-safe getter for mute state."""
        with self.lock:
            return self._muted

    @muted.setter
    def muted(self, value):
        """
        Thread-safe setter for mute, typically used on main thread.

        value can be a bool, which sets all channels to that mute state,
        or a list of bools for per-channel mute.
        """
        self.log.debug(f'Setting muted to {value} in setter')

        if self.mixer:
            message = {'command': 'set_mute', 'mute': value}
            os.write(self.write_fd, (json.dumps(message) + '\n').encode('utf-8'))
            self.log.debug(f'Property set: muted -> {value}')
        else:
            self.log.warning('Mixer object is not initialized; cannot set mute.')

    def update_mixer(self) -> None:
        """Update the mixer status and store in thread-safe properties."""
        if self.mixer:
            # Now you can query the mixer for updated information
            mixer_obj = self.mixer
            volume = mixer_obj.getvolume(units=aa.VOLUME_UNITS_PERCENTAGE)
            try:
                muted = mixer_obj.getmute()
                if type(muted) in (list, tuple):
                    muted = all(muted)
                else:
                    muted = bool(muted)
            except aa.ALSAAudioError:
                muted = False  # Assume not muted if unsupported
                if not self.mute_warned:
                    self.log.warning(
                        'Mixer does not support getmute(); '
                        'assuming unmuted.'
                    )
                    self.mute_warned = True
            with self.lock:
                self._volume = volume
                self._muted = muted

            self.log.debug(f'Mixer event: volume {volume}%, muted {muted}')
            if self.publish_guard:
                self.publish_guard.trigger()
        else:
            self.log.warning('Mixer object is not initialized.')

    def register_mixer(self, control: str, device: str) -> bool:
        """
        Open the ALSA mixer control and watch it for changes.

        Use the appropriate control name for your system (e.g., 'Master', 'PCM'). Return
        whether the mixer was opened; if not, the reason has been logged.
        """
        if self.mixer is not None:
            self.log.warning('Mixer is already being monitored.')
            return True
        # make sure the device is valid
        playback_devices = aa.pcms(aa.PCM_PLAYBACK)
        capture_devices = aa.pcms(aa.PCM_CAPTURE)
        valid_playback = device in playback_devices
        valid_capture = device in capture_devices
        if not (valid_playback or valid_capture):
            self.log.warning(f"Invalid device '{device}' for mixer.")
            self.log.info(
                f'Available playback devices: {playback_devices}'
            )
            self.log.info(
                f'Available capture devices: {capture_devices}'
            )
            return False
        # make sure the control is valid
        try:
            avail_controls = aa.mixers(device=device)
        except aa.ALSAAudioError:
            self.log.error(
                f'Error retrieving available mixers, '
                f"device '{device}' probably has no controls"
            )
            # which devices are available with controls?
            # This may display errors, unsuccessful in suppressing.
            self.log.info(
                'Checking which devices have available mixer controls. '
                'This may show ALSA lib errors, ignore them'
            )
            valid_devices = set()
            for playback_device in playback_devices:
                try:
                    mixers = aa.mixers(device=playback_device)
                    if mixers:
                        valid_devices.add(playback_device)
                except aa.ALSAAudioError:
                    pass
            for capture_device in capture_devices:
                try:
                    mixers = aa.mixers(device=capture_device)
                    if mixers:
                        valid_devices.add(capture_device)
                except aa.ALSAAudioError:
                    pass
            self.log.info(
                f'Devices with available mixer controls: {valid_devices}'
            )
            return False
        if is_auto(control):
            chosen = choose_control(avail_controls, alsa_volume_caps(device))
            if chosen is None:
                self.log.warning(
                    f"No control with a volume on device '{device}'. "
                    f'Its controls: {avail_controls}'
                )
                return False
            self.log.info(
                f"Chose control '{chosen}' on device '{device}' "
                f'from {avail_controls}'
            )
            control = chosen
            with self.lock:
                self._control = chosen
        if control not in avail_controls:
            self.log.warning(
                f"Invalid control '{control}' for device '{device}'."
            )
            try:
                avail_controls = aa.mixers(device=device)
                self.log.info(
                    f"Available mixer controls on device '{device}': "
                    f'{avail_controls}'
                )
            except aa.ALSAAudioError as e2:
                self.log.error(
                    f"Error retrieving available mixers, device '{device}': "
                    f'{e2}'
                )
            return False
        try:
            mixer = aa.Mixer(control=control, device=device)
        except aa.ALSAAudioError as e:
            self.log.warning(f'Error opening mixer: {e}')
            try:
                avail_controls = aa.mixers(device=device)
                self.log.info(
                    f"Available mixer controls on device '{device}': "
                    f'{avail_controls}'
                )
            except aa.ALSAAudioError as e2:
                self.log.error(
                    f"Error retrieving available mixers, device '{device}': "
                    f'{e2}'
                )
            return False

        # Get the pollable file descriptor and event mask
        # polldescriptors() returns a list of tuples: [(fd, event_mask), ...]
        descriptors = mixer.polldescriptors()
        if not descriptors:
            self.log.warning('Could not get poll descriptors for the mixer.')
            mixer.close()
            return False

        # In most cases, there will be only one descriptor
        fd, event_mask = descriptors[0]

        # Register the file descriptor with selector and callback
        # The 'data' field stores the mixer object.
        mixer_data = {'params': None, 'callback': self.handle_mixer_event}
        self.sel.register(fd, selectors.EVENT_READ, data=mixer_data)
        self.log.debug('Registered mixer fd with selector.')
        with self.lock:
            self.mixer = mixer
        self.log.info(f"Monitoring '{mixer.mixer()}' control on device '{device}'.")
        return True

    def set_alsa_mute(self, mute: bool, channel: int | None = None) -> None:
        """Set ALSA mute state for channel or all channels."""
        if self.mixer:
            self.log.debug(f'Set alsa mute to {mute} channel {channel}')
            try:
                if type(channel) is int:
                    self.mixer.setmute(bool(mute), channel)
                else:
                    self.mixer.setmute(bool(mute))
            except aa.ALSAAudioError:
                if not self.mute_warned:
                    self.log.warning(
                        'Mixer does not support setmute(); '
                        'cannot set mute state.'
                    )
                    self.mute_warned = True
        else:
            self.log.warning('Mixer object is not initialized; cannot set mute.')

    def set_alsa_volume(self, volume: int, channel: int | None = None) -> None:
        """Set ALSA volume for channel or all channels."""
        if self.mixer:
            self.log.debug(f'Set alsa volume to {volume} channel {channel}')
            try:
                if type(channel) is int:
                    self.mixer.setvolume(volume, channel=channel)
                else:
                    self.mixer.setvolume(volume)
            except aa.ALSAAudioError as e:
                self.log.error(f'Error setting alsa volume: {e}')
        else:
            self.log.warning('Mixer object is not initialized; cannot set volume.')

    def handle_mixer_event(self, _) -> None:
        """Handle mixer event callback."""
        # Read the event to clear the ALSA buffer and get new volume/status
        # We don't necessarily need the return values, but the read() call
        # is necessary to process the event within ALSA's C library.
        if self.mixer:
            self.mixer.handleevents()
            self.update_mixer()
        elif self.shutdown_event.is_set():
            self.log.debug('Mixer event while closing, ignored.')
        else:
            self.log.warning('Mixer object is not initialized in event handler.')

    def handle_message_event(self, _) -> None:
        """Handle pipe data callback when read end is ready."""
        read_fd = self.read_fd
        MAX_BUFFER_SIZE = 1024
        data = os.read(read_fd, MAX_BUFFER_SIZE)
        self.log.debug(f'Received data from pipe of length {len(data)}')
        if not data:
            # If read returns empty bytes, the write end may be closed
            if self.shutdown_event.is_set():
                self.log.debug('Main thread closed the pipe. Unregistering selector.')
                self.sel.unregister(read_fd)
                os.close(read_fd)
            else:
                self.log.debug('Shutdown event not set, continuing message handler.')
        elif len(data) > MAX_BUFFER_SIZE:
            self.log.error(f'Data length {len(data)} exceeds buffer size')
            # The remaining data will be lost
            while os.read(read_fd, MAX_BUFFER_SIZE):
                pass
            return
        else:
            if not self.mixer:
                self.log.warning(
                    'Mixer object is not initialized; cannot process message.'
                )
                return
            data = data.decode('utf-8')
            # More than one message could be received; handle them all
            messages = data.splitlines()
            for jmessage in messages:
                self.log.debug(f'Received message: {jmessage}')
                message = json.loads(jmessage)
                if message.get('command') == 'set_mute':
                    mute = message.get('mute', False)
                    if type(mute) in (list, tuple):
                        if all(item == mute[0] for item in mute):
                            self.set_alsa_mute(bool(mute[0]))
                        else:
                            for channel in range(len(mute)):
                                self.set_alsa_mute(bool(mute[channel]), channel)
                    else:
                        self.set_alsa_mute(bool(mute))
                elif message.get('command') == 'set_volume':
                    volume = message.get('volume', 50)
                    if type(volume) in (list, tuple):
                        if all(item == volume[0] for item in volume):
                            self.set_alsa_volume(int(volume[0]))
                        else:
                            for channel in range(len(volume)):
                                self.set_alsa_volume(
                                    int(volume[channel]), channel
                                )
                    else:
                        self.set_alsa_volume(int(volume))
                else:
                    self.log.warning(
                        f"Unknown command received: {message.get('command')}"
                    )
            # After processing, update mixer status (no event seems to fire)
            self.update_mixer()

    def run(self):
        """Monitor or initiate ALSA mixer events in thread worker."""
        # Register the read pipe
        read_data = {'params': self.read_fd, 'callback': self.handle_message_event}
        self.sel.register(self.read_fd, selectors.EVENT_READ, data=read_data)
        if not self.register_mixer(self._control, self.device):
            with self.lock:
                self._failed = True
            if self.publish_guard:
                self.publish_guard.trigger()  # Let the owner see the failure now
            self.sel.close()
            os.close(self.read_fd)
            return
        self.update_mixer()

        # Event loop
        self.log.debug('Waiting for mixer events')
        while not self.shutdown_event.is_set():
            # Wait for events without a timeout
            ready_list = self.sel.select()
            if not ready_list:
                self.log.debug('Empty ready list, closing')
                break

            for key, _ in ready_list:
                # Retrieve the stored data (mixer object and callback)
                stored = key.data
                callback = stored['callback']

                # Call the handler function
                callback(stored['params'])
        self.sel.close()

    def close(self):
        """Clean up resources. Callable from main thread."""
        self.log.debug('Closing MixerThread.')
        # Set first, so that the thread knows a mixer event without a mixer is the closing
        self.shutdown_event.set()
        if self.mixer:
            self.log.debug('Closing mixer.')
            with self.lock:
                self.mixer = None
        os.close(self.write_fd)
