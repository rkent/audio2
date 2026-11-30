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
from pathlib import Path
import re
import sys
from typing import Any, Dict, Iterator, List, Optional, Sequence, Tuple

from audio2_stream_tts_worker import AudioFormat, Request, serve

DEFAULT_VOICE = 'en_US-joe-medium'
# Folder of voices, relative to the working directory (that of audio2_play_node)
DEFAULT_DATA_DIR = 'piper_tts_voices'
# Piper voice names, such as en_US-joe-medium: nothing that could reach outside a data folder
_VOICE_NAME = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_-]*')

logger = logging.getLogger('piper_tts_worker')


class PiperWorkerEngine:
    """Piper voices, serving requests from audio2_play_node."""

    def __init__(self, options: argparse.Namespace):
        # Imported here, after serve() has protected stdout, since piper loads onnxruntime
        import piper
        self.piper = piper
        self.data_dirs = [Path(d) for d in (options.data_dir or [DEFAULT_DATA_DIR])]
        self.default_voice: str = options.voice
        self.cuda: bool = options.cuda
        self.download: bool = options.download
        self.loaded: Dict[str, Any] = {}
        # Loaded now if installed, so the first request does not wait for it
        if self.find_model(self.default_voice) is not None:
            self.load(self.default_voice)
        else:
            logger.warning('default voice %s is not in %s', self.default_voice,
                           ', '.join(str(d.resolve()) for d in self.data_dirs))

    def voices(self) -> List[str]:
        """Return the voices installed in the data folders."""
        names = {path.name[:-len('.onnx')] for data_dir in self.data_dirs
                 for path in data_dir.glob('*.onnx')}
        return sorted(names)

    def find_model(self, voice: str) -> Optional[Path]:
        for data_dir in self.data_dirs:
            path = data_dir / f'{voice}.onnx'
            if path.exists():
                return path
        return None

    def load(self, voice: str) -> Any:
        """Return the voice named voice, loading (and if allowed, downloading) it if needed."""
        if voice in self.loaded:
            return self.loaded[voice]
        if not _VOICE_NAME.fullmatch(voice):
            raise ValueError(f'invalid piper voice {voice!r}')
        path = self.find_model(voice)
        if path is None and self.download:
            from piper.download_voices import download_voice
            download_dir = self.data_dirs[0]
            download_dir.mkdir(parents=True, exist_ok=True)
            logger.info('downloading voice %s to %s', voice, download_dir.resolve())
            download_voice(voice, download_dir)
            path = self.find_model(voice)
        if path is None:
            raise ValueError(f'piper voice {voice} is not installed in '
                             + ', '.join(str(d.resolve()) for d in self.data_dirs))
        logger.info('loading voice %s', path)
        self.loaded[voice] = self.piper.PiperVoice.load(path, use_cuda=self.cuda)
        return self.loaded[voice]

    def synthesize(self, request: Request) -> Tuple[AudioFormat, Iterator[bytes]]:
        voice = self.load(request.voice or self.default_voice)
        audio_format = AudioFormat(samplerate=voice.config.sample_rate, channels=1,
                                   sample_format='s16')
        return audio_format, self.sentences(voice, request.text)

    @staticmethod
    def sentences(voice: Any, text: str) -> Iterator[bytes]:
        for chunk in voice.synthesize(text):
            yield chunk.audio_int16_bytes


def parse_options(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or '').strip().splitlines()[0])
    parser.add_argument('--data-dir', action='append', default=None,
                        help='folder of voices (VOICE.onnx and VOICE.onnx.json); may be given '
                        'more than once (default: piper_tts_voices, in the working directory)')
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
