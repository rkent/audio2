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
TinyTTS as a text-to-speech worker of audio2_play_node (provider "tiny-tts").

audio2_play_node starts this program once and sends it requests over stdin
(doc/tts_worker_protocol.md in audio2_stream). The text is split into sentences, and each is
sent as soon as it is synthesized, so speech starts after the first sentence rather than after
the whole text. Each sentence comes with silence at both ends (about 0.2 s before and 0.4 s
after), so that is trimmed, and a fixed pause put between sentences instead, about the pause
TinyTTS makes between sentences of one text.
"""

import argparse
from typing import Any, Optional, Sequence

from audio2_stream_tts.worker import run_worker
from audio2_tiny_tts.engine import DEFAULT_SENTENCE_PAUSE_S


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--checkpoint', default=None,
                        help='G.pth checkpoint (default: the one tiny_tts_vendor installs)')
    parser.add_argument('--speaker', default='MALE',
                        help='speaker for requests that do not name a voice')
    parser.add_argument('--speed', type=float, default=1.0,
                        help='speech speed (1.0 normal, 1.5 faster, 0.7 slower)')
    parser.add_argument('--sentence-pause', type=float, default=DEFAULT_SENTENCE_PAUSE_S,
                        help='seconds of silence between sentences')
    parser.add_argument('--cuda', action='store_true', help='use CUDA if available')
    return parser


def make_engine(options: argparse.Namespace) -> Any:
    from audio2_tiny_tts.engine import TinyEngine
    return TinyEngine(options.checkpoint, cuda=options.cuda, speaker=options.speaker,
                      speed=options.speed, sentence_pause=options.sentence_pause)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the tiny_tts_worker program."""
    run_worker('tiny_tts_worker', make_parser(), make_engine, argv)


if __name__ == '__main__':
    main()
