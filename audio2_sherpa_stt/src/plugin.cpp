// Exports SherpaSttEngine as the speech-to-text engine plugin "sherpa" (plugins.xml)

#include "pluginlib/class_list_macros.hpp"
#include "SherpaSttEngine.hpp"

PLUGINLIB_EXPORT_CLASS(audio2_sherpa_stt::SherpaSttEngine, audio2_stream::SttEngine)
