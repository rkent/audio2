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
espeak-ng (or espeak), run once for each text, shared by the worker and the HTTP server.

espeak is run with the text on its stdin, and the WAV file it writes to its stdout is read as it
arrives, so speech can start playing before espeak has finished.
"""

import io
import logging
import os
import shutil
import struct
import subprocess
import sys
import threading
from typing import cast, IO, Iterator, List, Optional, Sequence, Tuple

from audio2_stream_tts.audio import frame_bytes, SAMPLE_FORMATS
from audio2_stream_tts_worker import AudioFormat

# Programs tried, in order, when no program is given
PROGRAMS = ('espeak-ng', 'espeak')
# Bytes read from espeak at a time
READ_SIZE = 4096
# Longest WAV header accepted before the audio
MAX_HEADER = 1024 * 1024
# Sizes at least this large are placeholders, written by programs that cannot know the length
# (espeak writes 0x7ffff000 to a pipe)
PLACEHOLDER_SIZE = 0x7f000000
logger = logging.getLogger('audio2_espeak_tts')


def windows_install_dirs() -> List[str]:
    """Return where the Windows installers put espeak, which they do not add to PATH."""
    if sys.platform != 'win32':
        return []
    dirs = []
    for variable in ('ProgramFiles', 'ProgramFiles(x86)'):
        base = os.environ.get(variable)
        if base:
            dirs.append(os.path.join(base, 'eSpeak NG'))
            dirs.append(os.path.join(base, 'eSpeak', 'command_line'))
    return dirs


def find_program(candidates: Sequence[str] = PROGRAMS) -> Optional[str]:
    """Return the path of the first of candidates that is installed, or None."""
    for candidate in candidates:
        path = shutil.which(candidate)
        if path:
            return path
    install_path = os.pathsep.join(windows_install_dirs())
    for candidate in candidates:
        path = shutil.which(candidate, path=install_path) if install_path else None
        if path:
            return path
    return None


class WavHeader:
    """The parts of a WAV header needed to pass its audio on."""

    def __init__(self, audio_format: AudioFormat, data_size: Optional[int]):
        self.audio_format = audio_format
        # Bytes of audio, or None if the header does not say
        self.data_size = data_size

    @property
    def frame_bytes(self) -> int:
        return frame_bytes(self.audio_format)


def parse_wav_header(data: bytes) -> Optional[Tuple[WavHeader, int]]:
    """
    Parse the WAV header at the start of data.

    Return the header and the offset of the audio, or None if more data is needed. Raise
    ValueError if data is not a WAV file of a format the node plays.
    """
    if len(data) < 12:
        return None
    if data[:4] != b'RIFF' or data[8:12] != b'WAVE':
        raise ValueError('output is not a WAV file')
    offset = 12
    audio_format: Optional[AudioFormat] = None
    while len(data) >= offset + 8:
        chunk_id = data[offset:offset + 4]
        (chunk_size,) = struct.unpack_from('<I', data, offset + 4)
        if chunk_id == b'data':
            if audio_format is None:
                raise ValueError('WAV file has no format before its audio')
            data_size = chunk_size if 0 < chunk_size < PLACEHOLDER_SIZE else None
            return WavHeader(audio_format, data_size), offset + 8
        if chunk_id == b'fmt ':
            if len(data) < offset + 8 + chunk_size:
                return None  # Wait for the rest of the chunk
            audio_format = _parse_fmt(data[offset + 8:offset + 8 + chunk_size])
        # Chunks are padded to an even size
        offset += 8 + chunk_size + (chunk_size & 1)
    return None


def _parse_fmt(fmt: bytes) -> AudioFormat:
    if len(fmt) < 16:
        raise ValueError('WAV format chunk is too short')
    tag, channels, samplerate = struct.unpack_from('<HHI', fmt)
    (bits,) = struct.unpack_from('<H', fmt, 14)
    if tag == 0xFFFE and len(fmt) >= 26:  # WAVE_FORMAT_EXTENSIBLE: the tag is in the subformat
        (tag,) = struct.unpack_from('<H', fmt, 24)
    sample_formats = {value: name for name, value in SAMPLE_FORMATS.items()}
    sample_format = sample_formats.get((bits, tag))
    if sample_format is None:
        raise ValueError(f'unsupported WAV sample format (format {tag}, {bits} bits)')
    if channels == 0:
        raise ValueError('WAV file has no channels')
    return AudioFormat(samplerate=samplerate, channels=channels, sample_format=sample_format)


class EspeakEngine:
    """
    Speaks text with espeak.

    voice and speed are used for texts that do not give their own; '' and None leave espeak's
    defaults.
    """

    def __init__(self, program: Optional[str] = None, voice: str = '',
                 speed: Optional[int] = None):
        path = find_program([program] if program else PROGRAMS)
        if path is None:
            raise RuntimeError(f'{program} is not installed' if program
                               else 'neither espeak-ng nor espeak is installed')
        self.program = path
        self.voice = voice
        self.speed = speed
        logger.info('using %s', path)

    def command(self, voice: str = '', speed: Optional[float] = None) -> List[str]:
        """Return the command that speaks the text on its stdin."""
        argv = [self.program, '--stdout', '--stdin']
        voice = voice or self.voice
        if voice:
            if voice.startswith('-'):
                raise ValueError(f'invalid espeak voice {voice}')  # Would be taken as an option
            argv += ['-v', voice]
        speed = speed if speed is not None else self.speed
        if speed is not None:
            argv += ['-s', str(int(speed))]
        return argv

    def voices(self) -> List[str]:
        """Return the languages espeak speaks, as given to -v; or [] if it cannot list them."""
        try:
            result = subprocess.run([self.program, '--voices'], stdin=subprocess.DEVNULL,
                                    capture_output=True, timeout=10, check=True)
        except (OSError, subprocess.SubprocessError):
            return []
        voices: List[str] = []
        # The columns are Pty, Language, Age/Gender, VoiceName, File and Other Languages
        for line in result.stdout.decode('utf-8', 'replace').splitlines()[1:]:
            fields = line.split()
            if len(fields) >= 2 and fields[1] not in voices:
                voices.append(fields[1])
        return voices

    def stream(self, text: str, voice: str = '',
               speed: Optional[float] = None) -> Tuple[AudioFormat, Iterator[bytes]]:
        """
        Start speaking text; return its format, and its audio in whole frames as it arrives.

        Closing the iterator before its end stops espeak. The iterator raises RuntimeError if
        espeak fails.
        """
        # The text goes on stdin, so it can never be taken for an option
        process = subprocess.Popen(self.command(voice, speed), stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE)
        # Written from a separate thread, so espeak cannot block writing its output while
        # this blocks writing the text
        writer = threading.Thread(target=_write_input,
                                  args=(process.stdin, text.encode('utf-8')), daemon=True)
        writer.start()
        try:
            header, data = self._read_header(process)
        except BaseException:
            _finish(process, writer)
            raise
        return header.audio_format, self._audio(process, writer, header, data)

    def _read_header(self, process: 'subprocess.Popen[bytes]') -> Tuple[WavHeader, bytes]:
        """Read espeak's output up to the audio; return the header and the audio after it."""
        stdout = _stdout(process)
        data = b''
        while True:
            parsed = parse_wav_header(data)
            if parsed is not None:
                header, offset = parsed
                return header, data[offset:]
            if len(data) > MAX_HEADER:
                raise ValueError('WAV header is too long')
            piece = stdout.read1(READ_SIZE)
            if not piece:
                code = process.wait()
                if code != 0:
                    raise RuntimeError(f'{self.program} failed with code {code}')
                raise RuntimeError(f'{self.program} produced no audio')
            data += piece

    def _audio(self, process: 'subprocess.Popen[bytes]', writer: threading.Thread,
               header: WavHeader, data: bytes) -> Iterator[bytes]:
        """Yield espeak's audio as it arrives, in whole frames, then check that it succeeded."""
        stdout = _stdout(process)
        # If the request is cancelled, this generator is closed, and espeak is stopped
        try:
            remaining = header.data_size
            frame_size = header.frame_bytes
            partial = b''
            while True:
                if remaining is not None:
                    data = data[:remaining]
                    remaining -= len(data)
                data = partial + data
                whole = len(data) - len(data) % frame_size
                if whole:
                    yield data[:whole]
                partial = data[whole:]
                if remaining == 0:
                    break  # Anything after the audio is not audio
                data = stdout.read1(READ_SIZE)
                if not data:
                    break
            code = process.wait()
            if code != 0:
                raise RuntimeError(f'{self.program} failed with code {code}')
        finally:
            _finish(process, writer)


def _stdout(process: 'subprocess.Popen[bytes]') -> io.BufferedReader:
    """Return the stream of the process's stdout, which is buffered, as it is opened by Popen."""
    assert process.stdout is not None
    return cast(io.BufferedReader, process.stdout)


def _write_input(stream: Optional[IO[bytes]], text: bytes) -> None:
    assert stream is not None
    try:
        stream.write(text)
        stream.close()
    except OSError:
        pass  # espeak has exited, or was stopped


def _finish(process: 'subprocess.Popen[bytes]', writer: threading.Thread) -> None:
    """Stop espeak if it is still running, and wait for it and the writer."""
    if process.poll() is None:
        process.kill()
    process.wait()
    if process.stdout is not None:
        process.stdout.close()
    writer.join()
