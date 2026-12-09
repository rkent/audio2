#ifndef AUDIO2_STREAM_WHISPER_LANGUAGES_HPP
#define AUDIO2_STREAM_WHISPER_LANGUAGES_HPP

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

#endif  // AUDIO2_STREAM_WHISPER_LANGUAGES_HPP
