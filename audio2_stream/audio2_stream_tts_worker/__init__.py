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
Helper for text-to-speech workers of audio2_play_node.

Implements the worker side of doc/tts_worker_protocol.md in audio2_stream. A worker calls
serve() with a function that creates its engine; see serve() for what the engine provides.
"""

from dataclasses import dataclass
import json
import os
import queue
import signal
import struct
import sys
import threading
import traceback
from typing import Any, BinaryIO, Callable, List, Optional

PROTOCOL_VERSION = 1

# Sample formats, with the NumPy dtype of each
SAMPLE_DTYPES = {'s16': '<i2', 's32': '<i4', 'f32': '<f4'}
# Largest frame payload the node accepts
MAX_PAYLOAD = 16 * 1024 * 1024


@dataclass
class AudioFormat:
    """Format of a request's audio."""

    samplerate: int
    channels: int = 1
    sample_format: str = 's16'


@dataclass
class Request:
    """A synthesize request from the node."""

    id: int  # noqa: A003 - named as in the protocol
    text: str
    voice: str = ''
    model: str = ''
    format: str = ''  # noqa: A003 - named as in the protocol


class Cancelled(Exception):
    """Raised by Request pieces when the request has been cancelled."""


class _Output:
    """Frames written to the protocol stream, from any thread."""

    def __init__(self, stream: BinaryIO):
        self._stream = stream
        self._lock = threading.Lock()

    def frame(self, frame_type: bytes, payload: bytes) -> None:
        with self._lock:
            self._stream.write(frame_type + struct.pack('<I', len(payload)))
            self._stream.write(payload)
            self._stream.flush()

    def json_frame(self, frame_type: bytes, value: dict) -> None:
        self.frame(frame_type, json.dumps(value).encode('utf-8'))


def _claim_stdout() -> BinaryIO:
    """
    Take file descriptor 1 for the protocol, and send everything else written to it to stderr.

    Done at the file descriptor level, so output from C libraries is redirected too.
    """
    sys.stdout.flush()
    protocol_fd = os.dup(1)
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    if sys.platform == 'win32':
        import msvcrt
        msvcrt.setmode(protocol_fd, os.O_BINARY)
        msvcrt.setmode(sys.stdin.fileno(), os.O_BINARY)
    return os.fdopen(protocol_fd, 'wb', buffering=0)


def _to_bytes(piece: Any, audio_format: AudioFormat) -> bytes:
    """Convert one piece of audio to bytes in audio_format."""
    if isinstance(piece, (bytes, bytearray, memoryview)):
        return bytes(piece)
    if hasattr(piece, 'astype'):  # A NumPy array
        import numpy as np
        dtype = np.dtype(SAMPLE_DTYPES[audio_format.sample_format])
        array = np.asarray(piece)
        if dtype.kind == 'i' and array.dtype.kind == 'f':
            # Floats are -1.0 to 1.0; scale them to the integer range
            scale = float(np.iinfo(dtype).max)
            array = np.clip(array, -1.0, 1.0) * scale
        return array.astype(dtype).tobytes()
    raise TypeError(f'audio piece must be bytes or a NumPy array, not {type(piece).__name__}')


class _Server:

    def __init__(self, output: _Output):
        self.output = output
        self.requests: 'queue.Queue[Optional[Request]]' = queue.Queue()
        # Id of the request being synthesized, and whether it has been cancelled
        self.current_id: Optional[int] = None
        self.cancelled = threading.Event()

    def read_requests(self) -> None:
        """Read requests from stdin until it closes or a shutdown arrives."""
        for line in sys.stdin.buffer:
            try:
                message = json.loads(line)
            except ValueError:
                print(f'tts worker: ignoring invalid request {line!r}', file=sys.stderr)
                continue
            op = message.get('op') if isinstance(message, dict) else None
            if op == 'synthesize':
                self.requests.put(Request(
                    id=int(message['id']), text=str(message.get('text', '')),
                    voice=str(message.get('voice', '')), model=str(message.get('model', '')),
                    format=str(message.get('format', ''))))
            elif op == 'cancel':
                if message.get('id') == self.current_id:
                    self.cancelled.set()
            elif op == 'shutdown':
                break
        # The node is done with this worker
        self.cancelled.set()
        self.requests.put(None)

    def run(self, engine: Any) -> None:
        while True:
            request = self.requests.get()
            if request is None:
                return
            self.current_id = request.id
            self.cancelled.clear()
            error = self.synthesize(engine, request)
            self.current_id = None
            self.output.json_frame(b'E', {'id': request.id, 'error': error})

    def synthesize(self, engine: Any, request: Request) -> Optional[str]:
        """Send the audio for request; return an error message, or None."""
        try:
            audio_format, pieces = engine.synthesize(request)
            if audio_format.sample_format not in SAMPLE_DTYPES:
                return f'unknown sample format {audio_format.sample_format!r}'
            self.output.json_frame(b'F', {
                'id': request.id, 'samplerate': audio_format.samplerate,
                'channels': audio_format.channels,
                'sample_format': audio_format.sample_format})
            frame_bytes = audio_format.channels * int(audio_format.sample_format[1:]) // 8
            header = struct.pack('<I', request.id)
            # Most audio that fits in one frame, in whole audio frames
            max_bytes = (MAX_PAYLOAD - len(header)) // frame_bytes * frame_bytes
            for piece in pieces:
                if self.cancelled.is_set():
                    break
                data = _to_bytes(piece, audio_format)
                if len(data) % frame_bytes != 0:
                    return 'audio piece is not a whole number of frames'
                for start in range(0, len(data), max_bytes):
                    self.output.frame(b'A', header + data[start:start + max_bytes])
            return None
        except Cancelled:
            return None
        except Exception as error:  # noqa: B902 - any error of the engine fails the request
            traceback.print_exc(file=sys.stderr)
            return str(error) or type(error).__name__


def serve(make_engine: Callable[[], Any]) -> None:
    """
    Run a text-to-speech worker until the node shuts it down.

    make_engine() creates the engine. It is called after stdout has been taken for the
    protocol, so import heavy modules and load models in it (or in the engine's constructor):
    anything they write to stdout then goes to stderr. If it raises, the error is reported to
    the node and the worker exits.

    The engine provides:

    - synthesize(request: Request) -> Tuple[AudioFormat, Iterable]: the format of the audio,
      and its pieces, each bytes in that format or a NumPy array (floats are taken as -1.0 to
      1.0 and converted). Pieces are sent as they are produced, and the request stops between
      pieces if it is cancelled; request_cancelled() tells a long-running piece to stop early.
    - voices() -> List[str] (optional): the voices offered.
    """
    # Ctrl-C reaches the worker too; the node closes stdin when it stops
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    output = _Output(_claim_stdout())
    try:
        engine = make_engine()
        voices: List[str] = list(engine.voices()) if hasattr(engine, 'voices') else []
    except Exception as error:  # noqa: B902 - report any failure to start
        traceback.print_exc(file=sys.stderr)
        output.json_frame(b'H', {'protocol': PROTOCOL_VERSION,
                                 'error': str(error) or type(error).__name__})
        sys.exit(1)

    server = _Server(output)
    global _current_server
    _current_server = server
    output.json_frame(b'H', {'protocol': PROTOCOL_VERSION, 'voices': voices})
    threading.Thread(target=server.read_requests, daemon=True).start()
    server.run(engine)


_current_server: Optional[_Server] = None


def request_cancelled() -> bool:
    """Return True if the request being synthesized has been cancelled."""
    return _current_server is not None and _current_server.cancelled.is_set()


__all__ = ['AudioFormat', 'Cancelled', 'Request', 'request_cancelled', 'serve']
