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
KittenTTS as a text-to-speech worker of audio2_play_node (provider "kitten-tts").

audio2_play_node starts this program once and sends it requests over stdin
(doc/tts_worker_protocol.md in audio2_stream). The model is loaded and warmed up once. The
text is split into sentences, and each is sent as soon as it is synthesized.
"""

import argparse
import logging
import sys
from typing import Any, Iterator, List, Optional, Sequence, Tuple

from audio2_stream_tts_worker import AudioFormat, Request, serve


class KittenTtsWorkerEngine:
    """The KittenTTS model, serving requests from audio2_play_node."""

    def __init__(self, options: argparse.Namespace):
        # Imported here, after serve() has protected stdout, since kittenml is slow to load
        from audio2_kitten_tts.engine import KittenEngine
        self.engine = KittenEngine(options.model, voice=options.voice, speed=options.speed,
                                   backend=options.backend, cache_dir=options.cache_dir)

    def voices(self) -> List[str]:
        return self.engine.voices()

    def synthesize(self, request: Request) -> Tuple[AudioFormat, Iterator[Any]]:
        # Checks the voice now, so a bad one fails before any audio
        self.engine.voice_arguments(request.voice)
        return (AudioFormat(samplerate=self.engine.sample_rate, channels=1, sample_format='f32'),
                self.engine.sentences(request.text, request.voice))


def parse_options(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    from audio2_kitten_tts.engine import DEFAULT_MODEL
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--model', default=DEFAULT_MODEL,
                        help='Hugging Face model id, or the folder of a downloaded model '
                        f'(default: {DEFAULT_MODEL})')
    parser.add_argument('--voice', default='',
                        help="voice for requests that do not name one (default: the model's)")
    parser.add_argument('--speed', type=float, default=1.0,
                        help='speech speed (1.0 normal, 1.5 faster, 0.7 slower)')
    parser.add_argument('--backend', default='',
                        help="KittenTTS backend, such as torch or cuda (default: the model's)")
    parser.add_argument('--cache-dir', default='',
                        help="where downloaded models are kept (default: Hugging Face's cache)")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the kitten_tts_worker program."""
    options = parse_options(sys.argv[1:] if argv is None else argv)
    # stderr is the node's log; stdout belongs to the protocol
    logging.basicConfig(level=logging.INFO, stream=sys.stderr,
                        format='kitten_tts_worker: %(message)s')
    # Hugging Face's HTTP client logs every request of a model download at INFO
    # (httpx2 from huggingface_hub 2, httpx before it)
    for name in ('httpx', 'httpx2'):
        logging.getLogger(name).setLevel(logging.WARNING)
    serve(lambda: KittenTtsWorkerEngine(options))


if __name__ == '__main__':
    main()
