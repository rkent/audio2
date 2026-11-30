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

"""The interface of a text-to-speech engine, which its worker and HTTP server both use."""

from typing import Any, Iterable, List, Optional, Protocol, Tuple

from audio2_stream_tts_worker import AudioFormat

# A piece of audio: bytes in the stream's AudioFormat, or a NumPy array (floats from -1.0 to
# 1.0, converted to the format)
Piece = Any


class TtsEngine(Protocol):
    """
    A text-to-speech engine.

    stream() starts speaking text and returns the format of the audio and its pieces, which
    should be produced as they are synthesized (a sentence at a time, say), so a worker can
    play the first before the last is ready. It raises ValueError for a voice it does not
    have, or a speed it cannot use, before producing any audio; voice '' and speed None mean
    the engine's defaults.
    """

    def voices(self) -> List[str]:
        """Return the names of the voices that stream() accepts."""
        ...

    def stream(self, text: str, voice: str = '',
               speed: Optional[float] = None) -> Tuple[AudioFormat, Iterable[Piece]]:
        """Start speaking text; return its format and its audio pieces."""
        ...
