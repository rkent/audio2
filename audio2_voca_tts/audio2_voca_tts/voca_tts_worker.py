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
tiny-voca as a text-to-speech worker of audio2_play_node (provider "voca").

audio2_play_node starts this program once and sends it requests over stdin
(doc/tts_worker_protocol.md in audio2_stream). The model is loaded once. The text is split
into sentences, and each is sent as soon as it is synthesized.
"""

import argparse
from typing import Any, Optional, Sequence

from audio2_stream_tts.worker import run_worker


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--model-dir', default='',
                        help='folder of the model, as "hf download n4ze3m/tiny-voca" gives it '
                        '(default: the one tiny_voca_vendor installs)')
    parser.add_argument('--voice', default='',
                        help='voice for requests that do not name one: F2 (the default) or M2')
    parser.add_argument('--speed', type=float, default=1.0,
                        help='speech speed (1.0 normal, 1.5 faster, 0.7 slower)')
    parser.add_argument('--pitch-shift', type=float, default=0.0,
                        help='added to the log of the pitch (0.058 is about one semitone)')
    parser.add_argument('--pitch-range', type=float, default=1.0,
                        help='scales the pitch movement (1.0 as the model predicts it)')
    parser.add_argument('--sentence-pause', type=float, default=0.0,
                        help='seconds of silence added between sentences')
    parser.add_argument('--threads', type=int, default=0,
                        help="ONNX Runtime's threads (default: its own choice)")
    return parser


def make_engine(options: argparse.Namespace) -> Any:
    from audio2_voca_tts.engine import VocaEngine
    return VocaEngine(options.model_dir, voice=options.voice, speed=options.speed,
                      pitch_shift=options.pitch_shift, pitch_range=options.pitch_range,
                      sentence_pause=options.sentence_pause, threads=options.threads)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the voca_tts_worker program."""
    run_worker('voca_tts_worker', make_parser(), make_engine, argv)


if __name__ == '__main__':
    main()
