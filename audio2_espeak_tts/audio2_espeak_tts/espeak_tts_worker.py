#!/usr/bin/env python3
# Copyright (c) 2026 R. Kent James <kent@caspia.com>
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
espeak-ng (or espeak) as a text-to-speech worker of audio2_play_node (provider "espeak").

audio2_play_node starts this program once and sends it requests over stdin
(doc/tts_worker_protocol.md in audio2_stream). For each request, espeak is run with the text on
its stdin, and the WAV file it writes to its stdout is passed on as it arrives, so speech starts
playing before espeak has finished.
"""

import argparse
import logging
import sys
from typing import Iterator, List, Optional, Sequence, Tuple

from audio2_espeak_tts.espeak import Espeak
from audio2_stream_tts_worker import AudioFormat, Request, serve


class EspeakWorkerEngine:
    """Runs espeak for each request from audio2_play_node."""

    def __init__(self, options: argparse.Namespace):
        self.espeak = Espeak(options.program, voice=options.voice, speed=options.speed)

    def voices(self) -> List[str]:
        return self.espeak.voices()

    def synthesize(self, request: Request) -> Tuple[AudioFormat, Iterator[bytes]]:
        return self.espeak.stream(request.text, request.voice)


def parse_options(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--program', default=None,
                        help='espeak program to run (default: espeak-ng, or else espeak)')
    parser.add_argument('--voice', default='',
                        help="voice for requests that do not name one (default: espeak's)")
    parser.add_argument('--speed', type=int, default=None,
                        help="speed in words per minute (default: espeak's, 175)")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the espeak_tts_worker program."""
    options = parse_options(sys.argv[1:] if argv is None else argv)
    # stderr is the node's log; stdout belongs to the protocol
    logging.basicConfig(level=logging.INFO, stream=sys.stderr,
                        format='espeak_tts_worker: %(message)s')
    serve(lambda: EspeakWorkerEngine(options))


if __name__ == '__main__':
    main()
