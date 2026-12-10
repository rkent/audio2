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

// Exports WhisperSttEngine as the speech-to-text engine plugin "whisper", and
// SileroVoiceDetector as the voice activity detector plugin "silero" (plugins.xml)

#include "pluginlib/class_list_macros.hpp"
#include "SileroVoiceDetector.hpp"
#include "WhisperSttEngine.hpp"

PLUGINLIB_EXPORT_CLASS(audio2_whisper_stt::WhisperSttEngine, audio2_stream::SttEngine)
PLUGINLIB_EXPORT_CLASS(audio2_whisper_stt::SileroVoiceDetector, audio2_stream::VoiceDetector)
