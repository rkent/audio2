// Exports WhisperSttEngine as the speech-to-text engine plugin "whisper" (plugins.xml)

#include "pluginlib/class_list_macros.hpp"
#include "WhisperSttEngine.hpp"

PLUGINLIB_EXPORT_CLASS(audio2_whisper_stt::WhisperSttEngine, audio2_stream::SttEngine)
