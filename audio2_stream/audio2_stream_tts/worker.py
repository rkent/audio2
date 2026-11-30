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

"""Running a text-to-speech engine as a worker of audio2_play_node."""

import argparse
import logging
import sys
from typing import Any, Callable, Iterable, List, Optional, Sequence, Tuple

from audio2_stream_tts import quiet_http_logging
from audio2_stream_tts.engine import TtsEngine
from audio2_stream_tts_worker import AudioFormat, Request, serve


class EngineWorker:
    """Serves the requests of audio2_play_node with an engine (an engine.TtsEngine)."""

    def __init__(self, engine: TtsEngine):
        self.engine = engine

    def voices(self) -> List[str]:
        return list(self.engine.voices())

    def synthesize(self, request: Request) -> Tuple[AudioFormat, Iterable[Any]]:
        return self.engine.stream(request.text, request.voice)


def run_worker(program: str, parser: argparse.ArgumentParser,
               make_engine: Callable[[argparse.Namespace], TtsEngine],
               argv: Optional[Sequence[str]] = None) -> None:
    """
    Run the worker program named program until audio2_play_node shuts it down.

    The options are parsed with parser, from argv (default: the command line).
    make_engine(options) creates the engine. It is called once stdout belongs to the protocol,
    so import heavy modules and load models in it.
    """
    options = parser.parse_args(sys.argv[1:] if argv is None else argv)
    # stderr is the node's log; stdout belongs to the protocol
    logging.basicConfig(level=logging.INFO, stream=sys.stderr, format=f'{program}: %(message)s')
    quiet_http_logging()
    serve(lambda: EngineWorker(make_engine(options)))
