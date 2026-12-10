// Copyright (c) 2026 R. Kent James <kent@caspia.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef LIB__WHISPER_LANGUAGES_HPP_
#define LIB__WHISPER_LANGUAGES_HPP_

// Internal to the audio2_stream library; not installed.

#include <string>

#include "audio2_stream/visibility_control.hpp"

namespace audio2_stream
{

// The code of a language that a transcription server names, such as "en" for "english" or
// "English" (as OpenAI's and Groq's verbose_json replies give it), from Whisper's list of its
// languages and their other names. A code Whisper knows is returned as it is, in lower case. A
// name it does not know is returned as it is.
AUDIO2_STREAM_PUBLIC
std::string language_code(const std::string & name);

}  // namespace audio2_stream

#endif  // LIB__WHISPER_LANGUAGES_HPP_
