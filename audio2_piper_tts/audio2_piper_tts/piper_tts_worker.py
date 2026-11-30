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
Piper as a text-to-speech worker of audio2_play_node (provider "piper").

audio2_play_node starts this program once and sends it requests over stdin
(doc/tts_worker_protocol.md in audio2_stream). Each voice is loaded the first time it is used
and then kept, so later requests start at once. Piper synthesizes the text a sentence at a
time, and each sentence is sent as soon as it is ready.
"""

import argparse
import logging
import sys
from typing import Iterator, List, Optional, Sequence, Tuple

from audio2_piper_tts.engine import DEFAULT_DATA_DIR, DEFAULT_VOICE
from audio2_stream_tts_worker import AudioFormat, Request, serve


class PiperWorkerEngine:
    """Piper voices, serving requests from audio2_play_node."""

    def __init__(self, options: argparse.Namespace):
        # Imported here, after serve() has protected stdout, since piper loads onnxruntime
        from audio2_piper_tts.engine import PiperEngine
        self.engine = PiperEngine(options.data_dir, voice=options.voice, cuda=options.cuda,
                                  download=options.download)

    def voices(self) -> List[str]:
        return self.engine.voices()

    def synthesize(self, request: Request) -> Tuple[AudioFormat, Iterator[bytes]]:
        voice = self.engine.load(request.voice)
        audio_format = AudioFormat(samplerate=voice.config.sample_rate, channels=1,
                                   sample_format='s16')
        return audio_format, self.engine.sentences(voice, request.text)


def parse_options(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--data-dir', action='append', default=None,
                        help='folder of voices (VOICE.onnx and VOICE.onnx.json); may be given '
                        f'more than once (default: {DEFAULT_DATA_DIR}, in the working directory)')
    parser.add_argument('--voice', default=DEFAULT_VOICE,
                        help=f'voice for requests that do not name one (default: {DEFAULT_VOICE})')
    parser.add_argument('--download', action='store_true',
                        help='download voices that are not installed, into the first data folder')
    parser.add_argument('--cuda', action='store_true', help='use CUDA')
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the piper_tts_worker program."""
    options = parse_options(sys.argv[1:] if argv is None else argv)
    # stderr is the node's log; stdout belongs to the protocol
    logging.basicConfig(level=logging.INFO, stream=sys.stderr,
                        format='piper_tts_worker: %(message)s')
    serve(lambda: PiperWorkerEngine(options))


if __name__ == '__main__':
    main()
