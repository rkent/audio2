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
from typing import Any, Optional, Sequence

from audio2_piper_tts.engine import DEFAULT_DATA_DIR, DEFAULT_VOICE
from audio2_stream_tts.worker import run_worker


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--data-dir', action='append', default=None,
                        help='folder of voices (VOICE.onnx and VOICE.onnx.json); may be given '
                        f'more than once (default: {DEFAULT_DATA_DIR}, in the working directory)')
    parser.add_argument('--voice', default=DEFAULT_VOICE,
                        help=f'voice for requests that do not name one (default: {DEFAULT_VOICE})')
    parser.add_argument('--download', action='store_true',
                        help='download voices that are not installed, into the download folder')
    parser.add_argument('--download-dir', default='',
                        help='folder that voices are downloaded into, also searched for voices '
                        '(default: the first data folder)')
    parser.add_argument('--cuda', action='store_true', help='use CUDA')
    return parser


def make_engine(options: argparse.Namespace) -> Any:
    # Imported here, once stdout belongs to the protocol, since piper loads onnxruntime
    from audio2_piper_tts.engine import PiperEngine
    return PiperEngine(options.data_dir, voice=options.voice, cuda=options.cuda,
                       download=options.download, download_dir=options.download_dir)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the piper_tts_worker program."""
    run_worker('piper_tts_worker', make_parser(), make_engine, argv)


if __name__ == '__main__':
    main()
