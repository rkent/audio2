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
How tiny-voca cuts text into utterances.

Adapted from tiny_voca/infer.py of tiny-voca (https://github.com/n4ze3m/tiny-voca, Apache-2.0,
by Muhammed Nazeem), which needs torch, so that its sentences are cut as the model expects:
not after a title or an initial ("Dr. Patel"), nor at a colon or semicolon, unlike
audio2_stream_tts.text.split_sentences.
"""

import re
from typing import List

# JavaScript's \s, which tiny-voca's browser demo uses, takes U+FEFF too
_SPACE = re.compile('[\\s\ufeff]+')
_SENTENCE_END = re.compile(
    r"""(?:(?<=[.!?…])|(?<=[.!?…]["')\]]))\s+(?=["'(\[]?[A-Z0-9])""")
_NOT_AN_END = re.compile(
    r'(?:\b(?:mr|mrs|ms|dr|prof|sr|jr|st|vs|etc|no|inc|ltd|co|e\.g|i\.e|a\.m|p\.m)|\b[A-Z])\.$',
    re.IGNORECASE | re.ASCII)
_CLAUSE_END = re.compile(r'(?<=[,;:—])\s+')
_TEXT_END = re.compile('[\\s\ufeff]+$')
# These may stand after the last mark: She said "go!"
_CLOSING = '"\'”’)]»'


def sentences(text: str) -> List[str]:
    """Return the sentences of text, not broken after a title or an initial, or in a number."""
    parts: List[str] = []
    current = ''
    for piece in _SENTENCE_END.split(_SPACE.sub(' ', text).strip()):
        current = f'{current} {piece}' if current else piece
        if not _NOT_AN_END.search(current):
            parts.append(current)
            current = ''
    if current:
        parts.append(current)
    return [part for part in parts if any(char.isalnum() for char in part)]


def finished(text: str) -> str:
    """
    Return text with a full stop added if it ends without a mark.

    Before a final mark the voice lengthens the last syllable and lets the sound fall; without
    one the audio breaks off. A face or another sign after the last word is no mark
    ("see you :)"); a comma or a colon is one.
    """
    body = _TEXT_END.sub('', text)
    if not body:
        return text
    last = _SPACE.split(body)[-1]
    if any(char.isalnum() for char in last):
        marked = last.rstrip(_CLOSING)[-1:] in tuple('.!?…,;:')
    else:
        marked = any(char in '.!?…' for char in last) or last in (',', ';', ':')
    return text if marked else body + '.'


def shorter(text: str) -> List[str]:
    """
    Return text in smaller pieces, for a sentence too long for one call of the model.

    Cuts after commas and the like if it has any, else in two between words; [] for a single
    word.
    """
    pieces = _CLAUSE_END.split(text)
    if len(pieces) > 1:
        return pieces
    words = text.split(' ')
    if len(words) < 2:
        return []
    half = (len(words) + 1) // 2
    return [' '.join(words[:half]), ' '.join(words[half:])]
