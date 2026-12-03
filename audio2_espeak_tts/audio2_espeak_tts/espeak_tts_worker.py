#!/usr/bin/env python3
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

"""
espeak-ng (or espeak) as a text-to-speech worker of audio2_play_node (provider "espeak").

audio2_play_node starts this program once and sends it requests over stdin
(doc/tts_worker_protocol.md in audio2_stream). For each request, espeak is run with the text on
its stdin, and the WAV file it writes to its stdout is passed on as it arrives, so speech starts
playing before espeak has finished.
"""

import argparse
from typing import Optional, Sequence

from audio2_espeak_tts.engine import EspeakEngine
from audio2_stream_tts.worker import run_worker


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--program', default=None,
                        help='espeak program to run (default: espeak-ng, or else espeak)')
    parser.add_argument('--voice', default='',
                        help="voice for requests that do not name one (default: espeak's)")
    parser.add_argument('--speed', type=int, default=None,
                        help="speed in words per minute (default: espeak's, 175)")
    return parser


def make_engine(options: argparse.Namespace) -> EspeakEngine:
    return EspeakEngine(options.program, voice=options.voice, speed=options.speed)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the espeak_tts_worker program."""
    run_worker('espeak_tts_worker', make_parser(), make_engine, argv)


if __name__ == '__main__':
    main()
