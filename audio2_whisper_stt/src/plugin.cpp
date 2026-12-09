// Exports WhisperSttEngine as the speech-to-text engine plugin "whisper", and
// SileroVoiceDetector as the voice activity detector plugin "silero" (plugins.xml)

#include "pluginlib/class_list_macros.hpp"
#include "SileroVoiceDetector.hpp"
#include "WhisperSttEngine.hpp"

PLUGINLIB_EXPORT_CLASS(audio2_whisper_stt::WhisperSttEngine, audio2_stream::SttEngine)
PLUGINLIB_EXPORT_CLASS(audio2_whisper_stt::SileroVoiceDetector, audio2_stream::VoiceDetector)
