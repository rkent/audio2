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

"""Test helpers: running a worker through the worker protocol, and reading WAV files."""

import array
from dataclasses import dataclass
import io
import json
import os
import struct
import subprocess
import sys
import tempfile
from typing import Any, Dict, IO, List, Optional, Sequence, Tuple
import wave

# A frame of the protocol: its type (b'H', b'F', b'A' or b'E') and payload
Frame = Tuple[bytes, bytes]


def read_exact(stream: IO[bytes], size: int) -> bytes:
    """Read size bytes from stream; raise EOFError if it ends first."""
    data = b''
    while len(data) < size:
        chunk = stream.read(size - len(data))
        if not chunk:
            raise EOFError('the worker closed its stdout')
        data += chunk
    return data


def read_frame(stream: IO[bytes]) -> Frame:
    """Read one frame of the worker protocol."""
    header = read_exact(stream, 5)
    (length,) = struct.unpack('<I', header[1:])
    return header[:1], read_exact(stream, length)


@dataclass
class WorkerRun:
    """What a worker sent, up to the end of the last request, and what it logged."""

    frames: List[Frame]
    log: str
    returncode: Optional[int] = None

    def of_type(self, frame_type: bytes) -> List[Any]:
        """Return the JSON payloads of the frames of frame_type (b'H', b'F' or b'E')."""
        return [json.loads(payload) for kind, payload in self.frames if kind == frame_type]

    @property
    def hello(self) -> Dict[str, Any]:
        return self.of_type(b'H')[0]

    @property
    def formats(self) -> List[Dict[str, Any]]:
        return self.of_type(b'F')

    @property
    def ends(self) -> List[Dict[str, Any]]:
        return self.of_type(b'E')

    def audio_frames(self, request_id: int) -> List[bytes]:
        """Return the audio of each audio frame of a request (without its request id)."""
        pieces = [payload for kind, payload in self.frames
                  if kind == b'A' and struct.unpack('<I', payload[:4])[0] == request_id]
        return [piece[4:] for piece in pieces]

    def audio(self, request_id: int) -> bytes:
        """Return all of a request's audio."""
        return b''.join(self.audio_frames(request_id))


def run_worker(command: Sequence[str], requests: Sequence[Dict[str, Any]],
               pythonpath: Sequence[str] = (), cwd: Optional[str] = None,
               timeout: float = 60) -> WorkerRun:
    """
    Run a worker program, send it requests, and return what it sent and logged.

    command is the program and its arguments (often [sys.executable, '-m', 'pkg.worker', ...]),
    run with pythonpath ahead of PYTHONPATH. Reading stops at the end of the last request, or at
    a hello frame that reports an error. stdin stays open until then, because the worker takes
    its closing to mean the node is done, and cancels the request it is working on.
    """
    env = dict(os.environ)
    env['PYTHONPATH'] = os.pathsep.join([*pythonpath, env.get('PYTHONPATH', '')])
    with tempfile.TemporaryFile() as log:
        worker = subprocess.Popen(list(command), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=log, env=env, cwd=cwd)
        assert worker.stdin is not None and worker.stdout is not None
        try:
            for request in requests:
                worker.stdin.write((json.dumps(request) + '\n').encode())
            worker.stdin.flush()
            frames = [read_frame(worker.stdout)]
            if 'error' not in json.loads(frames[0][1]):
                ends = 0
                while ends < len(requests):
                    frames.append(read_frame(worker.stdout))
                    ends += frames[-1][0] == b'E'
            worker.stdin.close()
            returncode = worker.wait(timeout=timeout)
        finally:
            if worker.poll() is None:
                worker.kill()
                worker.wait()
        log.seek(0)
        return WorkerRun(frames, log.read().decode('utf-8', 'replace'), returncode)


def python_worker(module: str, *args: str) -> List[str]:
    """Return the command that runs a worker module with this Python."""
    return [sys.executable, '-m', module, *args]


def read_wav(data: bytes) -> Tuple[Tuple[int, int, int], List[int]]:
    """Return a 16-bit WAV file's (rate, channels, sample width) and samples."""
    with wave.open(io.BytesIO(data)) as wav:
        params = (wav.getframerate(), wav.getnchannels(), wav.getsampwidth())
        samples = array.array('h', wav.readframes(wav.getnframes()))
    if sys.byteorder != 'little':
        samples.byteswap()
    return params, list(samples)
