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

"""Tests of audio2_voca_tts.text, tiny-voca's rules for cutting text into utterances."""

from audio2_voca_tts.text import finished, sentences, shorter


def test_sentences() -> None:
    assert sentences('Hello there.  How are you?\nFine!') == [
        'Hello there.', 'How are you?', 'Fine!']
    # Not after a title, an initial or an abbreviation, nor in a number or at a colon
    assert sentences('Dr. Patel paid $12.99 at 3 p.m. Then J. R. left: bye.') == [
        'Dr. Patel paid $12.99 at 3 p.m. Then J. R. left: bye.']
    assert sentences('She said "Go!" Then she left.') == ['She said "Go!"', 'Then she left.']
    # Sentences with nothing to say are dropped
    assert sentences('Hi. ... !!') == ['Hi. ... !!']
    assert sentences('...') == []
    assert sentences('') == []


def test_finished() -> None:
    assert finished('Hello') == 'Hello.'
    assert finished('Hello  ') == 'Hello.'
    assert finished('Hello!') == 'Hello!'
    assert finished('Wait,') == 'Wait,'
    assert finished('She said "go!"') == 'She said "go!"'
    # A face is no mark
    assert finished('See you :)') == 'See you :).'
    assert finished('') == ''


def test_shorter() -> None:
    assert shorter('First, second; third') == ['First,', 'second;', 'third']
    assert shorter('one two three') == ['one two', 'three']
    assert shorter('word') == []
