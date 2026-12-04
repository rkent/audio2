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
Show the level of an ALSA capture device, continuously, in dBFS.

For each channel, every --interval seconds, it shows the peak and RMS level in dBFS
(0 dBFS is full scale; the RMS of a full-scale sine is -3 dBFS), a bar from --floor to
0 dBFS, the highest peak of the last --hold seconds, and CLIP when a peak reaches full scale.

It records 32 bit samples with arecord (from alsa-utils), so the device must take them: a
device with plug, such as ros_mike, converts for any card. It needs only Python and arecord,
not ROS, so it can also be run directly on a host without ROS:
python3 alsa_gain/alsa_gain/level_meter.py.
"""

import argparse
import array
import math
import subprocess
import sys
import time

FULL_SCALE = 2 ** 31  # 32 bit samples
CLIP_DB = -0.1        # a peak at or above this counts as clipping


def to_db(value: float) -> float:
    """Convert a level, as a fraction of full scale, to dBFS; -inf for silence."""
    return 20.0 * math.log10(value) if value > 0 else -math.inf


def channel_levels(samples, channels: int) -> list[tuple[float, float]]:
    """
    Return the (peak, RMS) level in dBFS of each channel of interleaved 32 bit samples.

    samples is a sequence of signed 32 bit integers, the channels interleaved.
    """
    levels = []
    for channel in range(channels):
        values = samples[channel::channels]
        if not values:
            levels.append((-math.inf, -math.inf))
            continue
        peak = max(abs(v) for v in values)
        rms = math.sqrt(sum(v * v for v in values) / len(values))
        levels.append((to_db(min(peak / FULL_SCALE, 1.0)), to_db(rms / FULL_SCALE)))
    return levels


def format_db(db: float) -> str:
    """Format a dBFS level in 6 characters."""
    return '  -inf' if db == -math.inf else f'{db:6.1f}'


def bar(rms_db: float, peak_db: float, floor_db: float, width: int) -> str:
    """Draw a bar from floor_db to 0 dBFS: filled to the RMS level, '|' at the peak."""
    def position(db):
        if db == -math.inf or db <= floor_db:
            return 0
        return min(width, round((db - floor_db) / -floor_db * width))
    cells = ['#'] * position(rms_db) + ['-'] * (width - position(rms_db))
    peak = position(peak_db)
    if peak > 0:
        cells[peak - 1] = '|'
    return ''.join(cells)


class PeakHold:
    """The highest peak of each channel over the last hold seconds, and recent clipping."""

    def __init__(self, channels: int, hold: float):
        self.hold = hold
        self.peaks = [(-math.inf, 0.0)] * channels  # (level, time)
        self.clips = [-math.inf] * channels         # time of the last clip

    def update(self, channel: int, peak_db: float, now: float) -> tuple[float, bool]:
        """Record a peak; return the held peak and whether the channel clipped recently."""
        held, since = self.peaks[channel]
        if peak_db >= held or now - since > self.hold:
            self.peaks[channel] = (peak_db, now)
        if peak_db >= CLIP_DB:
            self.clips[channel] = now
        return self.peaks[channel][0], now - self.clips[channel] <= self.hold


def start_capture(device: str, channels: int, rate: int) -> subprocess.Popen:
    """
    Start arecord, writing raw 32 bit little-endian samples to its standard output.

    arecord reads whatever period size the device uses, which pyalsaaudio before 0.9 cannot
    when it is large, as with dsnoop.
    """
    return subprocess.Popen(
        ['arecord', '-q', '-D', device, '-t', 'raw', '-f', 'S32_LE',
         '-r', str(rate), '-c', str(channels)],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE)


def main(args=None) -> None:
    """Show the level of a capture device until Ctrl+C."""
    parser = argparse.ArgumentParser(
        description='Show the level of an ALSA capture device, continuously, in dBFS.')
    parser.add_argument('-D', '--device', default='default',
                        help='capture device, e.g. ros_mike (default: default)')
    parser.add_argument('-c', '--channels', type=int, default=2,
                        help='number of channels (default: 2)')
    parser.add_argument('-r', '--rate', type=int, default=48000,
                        help='sample rate in Hz (default: 48000)')
    parser.add_argument('-i', '--interval', type=float, default=0.1,
                        help='seconds between updates (default: 0.1)')
    parser.add_argument('--floor', type=float, default=-60.0,
                        help='dBFS at the left end of the bar (default: -60)')
    parser.add_argument('--hold', type=float, default=2.0,
                        help='seconds to hold the highest peak and CLIP (default: 2)')
    parser.add_argument('--lines', action='store_true',
                        help='print a line per update instead of redrawing in place '
                             '(the default when the output is not a terminal)')
    opts = parser.parse_args(args)
    if opts.channels < 1 or opts.rate < 1 or opts.interval <= 0 or opts.floor >= 0:
        parser.error('channels, rate and interval must be positive, and floor negative')

    try:
        capture = start_capture(opts.device, opts.channels, opts.rate)
    except FileNotFoundError:
        sys.exit('arecord not found: install alsa-utils')

    lines = opts.lines or not sys.stdout.isatty()
    hold = PeakHold(opts.channels, opts.hold)
    frames_per_update = max(1, round(opts.rate * opts.interval))
    width = 40
    drawn = False
    if array.array('i').itemsize != 4:
        sys.exit('This platform has no 32 bit array type')
    update_bytes = frames_per_update * opts.channels * 4
    print(f"Level of '{opts.device}' in dBFS ({opts.channels} channels, {opts.rate} Hz). "
          'Ctrl+C to stop.')
    try:
        while True:
            data = capture.stdout.read(update_bytes)
            if len(data) < update_bytes:  # arecord stopped
                error = capture.stderr.read().decode(errors='replace').strip()
                sys.exit(f"Cannot record from '{opts.device}': {error or 'arecord stopped'}")
            samples = array.array('i', data)
            if sys.byteorder == 'big':
                samples.byteswap()
            now = time.monotonic()
            rows = []
            for channel, (peak_db, rms_db) in enumerate(
                    channel_levels(samples, opts.channels)):
                held, clipped = hold.update(channel, peak_db, now)
                rows.append((channel, peak_db, rms_db, held, clipped))
            if lines:
                print('  '.join(f'ch{c + 1} RMS {format_db(r)} peak {format_db(p)}'
                                + (' CLIP' if clip else '')
                                for c, p, r, _, clip in rows), flush=True)
                continue
            if drawn:
                sys.stdout.write(f'\x1b[{len(rows)}F')  # back to the first row
            for channel, peak_db, rms_db, held, clipped in rows:
                sys.stdout.write(
                    f'ch{channel + 1}  RMS {format_db(rms_db)}  peak {format_db(peak_db)}  '
                    f'[{bar(rms_db, peak_db, opts.floor, width)}]  '
                    f'hold {format_db(held)}{"  CLIP" if clipped else "      "}\x1b[K\n')
            sys.stdout.flush()
            drawn = True
    except KeyboardInterrupt:
        pass
    finally:
        capture.terminate()
        capture.wait()


if __name__ == '__main__':
    main()
