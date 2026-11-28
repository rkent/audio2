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
the whole text.
"""

import argparse
import logging
import re
import sys
from typing import Any, Iterator, List, Optional, Sequence, Tuple

from audio2_stream_tts_worker import AudioFormat, Request, serve

# A sentence ends at . ! ? ; or : followed by white space, or at a line break
_SENTENCE_END = re.compile(r'(?<=[.!?;:])\s+|\n+')


def split_sentences(text: str) -> List[str]:
    """Split text into sentences, dropping pieces with nothing to say (only punctuation)."""
    return [piece.strip() for piece in _SENTENCE_END.split(text)
            if any(c.isalnum() for c in piece)]


class TinyTtsWorkerEngine:
    """The TinyTTS model, serving requests from audio2_play_node."""

    def __init__(self, options: argparse.Namespace):
        # Imported here, after serve() has protected stdout, since torch is slow to load
        from tiny_tts_server import engine
        self.engine = engine
        self.speaker = engine.resolve_speaker(options.speaker)
        self.speed = options.speed
        self.model = engine.load_model(options.checkpoint, options.cuda)

    def voices(self) -> List[str]:
        return list(self.engine.SPEAKERS)

    def synthesize(self, request: Request) -> Tuple[AudioFormat, Iterator[Any]]:
        speaker = self.engine.resolve_speaker(request.voice, self.speaker)
        return (AudioFormat(samplerate=self.engine.SAMPLE_RATE, channels=1, sample_format='f32'),
                self.sentences(request.text, speaker))

    def sentences(self, text: str, speaker: str) -> Iterator[Any]:
        for sentence in split_sentences(text):
            yield self.engine.synthesize_pcm(self.model, sentence, speaker=speaker,
                                             speed=self.speed)


def parse_options(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--checkpoint', default=None,
                        help='G.pth checkpoint (default: the one tiny_tts_vendor installs)')
    parser.add_argument('--speaker', default='MALE',
                        help='speaker for requests that do not name a voice')
    parser.add_argument('--speed', type=float, default=1.0,
                        help='speech speed (1.0 normal, 1.5 faster, 0.7 slower)')
    parser.add_argument('--cuda', action='store_true', help='use CUDA if available')
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> None:
    """Entry point of the tiny_tts_worker program."""
    options = parse_options(sys.argv[1:] if argv is None else argv)
    # stderr is the node's log; stdout belongs to the protocol
    logging.basicConfig(level=logging.INFO, stream=sys.stderr,
                        format='tiny_tts_worker: %(message)s')
    serve(lambda: TinyTtsWorkerEngine(options))


if __name__ == '__main__':
    main()
