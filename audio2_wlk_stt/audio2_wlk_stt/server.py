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
The HTTP API of wlk_stt_server: OpenAI's audio transcription request, and its replies.

The transcriber is passed in, so the API can be tested without WhisperLiveKit's models. FastAPI
and soundfile are imported only when used; WhisperLiveKit installs both.
"""

from dataclasses import dataclass, field
import io
import logging
import time
from typing import Any, Dict, List, Optional, Protocol, Tuple

import numpy as np

_LOGGER = logging.getLogger(__name__)

# The sample rate of the audio a transcriber takes
SAMPLE_RATE = 16000
# The response_format values served. OpenAI's srt and vtt are not
RESPONSE_FORMATS = ('json', 'verbose_json', 'text')
# Largest audio file accepted, in bytes: 10 minutes of 16 kHz WAV is 19 MB
MAX_UPLOAD_BYTES = 100 * 1024 * 1024


@dataclass
class Segment:
    """A piece of a transcript, with its times in seconds from the start of the audio."""

    start: float
    end: float
    text: str
    # Mean of the log probabilities of the segment's tokens, if the backend gives them
    avg_logprob: Optional[float] = None


@dataclass
class Transcript:
    """What a transcriber heard: segments of text, and their language if it is known."""

    segments: List[Segment] = field(default_factory=list)
    language: Optional[str] = None

    @property
    def text(self) -> str:
        """Return the text of all the segments."""
        return ' '.join(piece for piece in (s.text.strip() for s in self.segments) if piece)


class TranscriptionError(Exception):
    """A transcription that failed, with the HTTP status of the reply."""

    def __init__(self, message: str, status: int = 500) -> None:
        super().__init__(message)
        self.status = status


class Transcriber(Protocol):
    """Speech-to-text, as wlk_stt_server uses it."""

    # The model, as GET /v1/models lists it
    model: str

    async def transcribe(self, audio: Any, language: Optional[str],
                         prompt: Optional[str]) -> Transcript:
        """
        Return the transcript of audio, a float32 NumPy array of 16 kHz mono samples.

        language is a code such as "en", or None to detect it (or use the transcriber's
        default). prompt, if given, is text that precedes the audio. Raises ValueError for a
        request the transcriber cannot serve, and TranscriptionError for a failure.
        """
        ...


def decode_audio(data: bytes) -> Any:
    """
    Return the audio of a sound file as float32 16 kHz mono samples.

    Takes any format libsndfile reads, such as WAV, FLAC, Ogg and MP3. Channels are averaged.
    Raises ValueError for a file that cannot be read.
    """
    import soundfile

    try:
        samples, rate = soundfile.read(io.BytesIO(data), dtype='float32', always_2d=True)
    except Exception as error:  # noqa: B902 - soundfile's errors differ between its versions
        raise ValueError(f'the audio file could not be read: {error}') from None
    mono = samples.mean(axis=1, dtype=np.float32)
    if rate != SAMPLE_RATE and len(mono):
        import librosa
        mono = librosa.resample(mono, orig_sr=rate, target_sr=SAMPLE_RATE).astype(np.float32)
    return mono


def format_reply(transcript: Transcript, response_format: str,
                 duration: float) -> Tuple[Any, str]:
    """Return the body of a reply and its kind, "json" or "text", as OpenAI gives them."""
    if response_format == 'text':
        return transcript.text, 'text'
    if response_format == 'json':
        return {'text': transcript.text}, 'json'
    segments = []
    for index, segment in enumerate(transcript.segments):
        item: Dict[str, Any] = {
            'id': index,
            'start': round(segment.start, 3),
            'end': round(segment.end, 3),
            'text': segment.text,
        }
        if segment.avg_logprob is not None:
            item['avg_logprob'] = segment.avg_logprob
        segments.append(item)
    body: Dict[str, Any] = {'task': 'transcribe'}
    if transcript.language:
        body['language'] = transcript.language
    body.update(duration=round(duration, 3), text=transcript.text, segments=segments)
    return body, 'json'


def create_app(transcriber: Transcriber, info: Optional[Dict[str, Any]] = None) -> Any:
    """
    Return a FastAPI app serving transcriber.

    - POST /v1/audio/transcriptions, as OpenAI's: a multipart/form-data request with the
      audio in its field "file", and optionally "language", "prompt" and "response_format"
      ("json", the default, "verbose_json" or "text"). "model" and OpenAI's other fields are
      accepted and ignored. A bad request gets a 4xx status and OpenAI's
      {"error": {"message": "...", "type": "..."}}; a failure, a 5xx status and the same.
    - GET /v1/models lists the model.
    - GET /health returns {"status": "ok", "engine": "wlk"} and the items of info.
    """
    from fastapi import FastAPI, File, Form, UploadFile
    from fastapi.responses import JSONResponse, PlainTextResponse
    from starlette.concurrency import run_in_threadpool

    app = FastAPI(title='wlk_stt_server')

    def error(message: str, status: int) -> Any:
        kind = 'invalid_request_error' if status < 500 else 'server_error'
        return JSONResponse({'error': {'message': message, 'type': kind}}, status_code=status)

    @app.post('/v1/audio/transcriptions')
    async def transcriptions(file: UploadFile = File(...),
                             language: str = Form(''),
                             prompt: str = Form(''),
                             response_format: str = Form('json')) -> Any:
        if response_format not in RESPONSE_FORMATS:
            return error(f'response_format must be one of {", ".join(RESPONSE_FORMATS)}', 400)
        data = await file.read(MAX_UPLOAD_BYTES + 1)
        if not data:
            return error('the audio file is empty', 400)
        if len(data) > MAX_UPLOAD_BYTES:
            return error(f'the audio file is larger than {MAX_UPLOAD_BYTES} bytes', 413)
        try:
            audio = await run_in_threadpool(decode_audio, data)
        except ValueError as failure:
            return error(str(failure), 400)
        duration = len(audio) / SAMPLE_RATE
        code = language.strip().lower()
        started = time.monotonic()
        try:
            transcript = await transcriber.transcribe(
                audio, None if code in ('', 'auto') else code, prompt or None)
        except ValueError as failure:
            return error(str(failure), 400)
        except TranscriptionError as failure:
            _LOGGER.error('transcription failed: %s', failure)
            return error(str(failure), failure.status)
        except Exception as failure:  # noqa: B902 - report any failure of the engine
            _LOGGER.exception('transcription failed')
            return error(str(failure) or type(failure).__name__, 500)
        _LOGGER.debug('%.2f s of audio in %.2f s: %r', duration, time.monotonic() - started,
                      transcript.text)
        body, kind = format_reply(transcript, response_format, duration)
        return PlainTextResponse(body) if kind == 'text' else JSONResponse(body)

    @app.get('/v1/models')
    async def models() -> Any:
        return {'object': 'list', 'data': [
            {'id': transcriber.model, 'object': 'model', 'owned_by': 'whisperlivekit'}]}

    @app.get('/health')
    async def health() -> Any:
        return {'status': 'ok', 'engine': 'wlk', **(info or {})}

    return app
