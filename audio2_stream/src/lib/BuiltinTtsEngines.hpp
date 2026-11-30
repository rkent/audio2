#ifndef AUDIO2_STREAM_BUILTINTTSENGINES_HPP
#define AUDIO2_STREAM_BUILTINTTSENGINES_HPP

// Internal to the audio2_stream library; not installed.
//
// The text-to-speech providers built into audio2_stream: HTTP templates. (espeak and piper are
// workers, in the audio2_espeak_tts and audio2_piper_tts packages.)

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/TtsEngine.hpp"
#include "audio2_stream/visibility_control.hpp"

namespace audio2_stream
{

// A request to a speech server described by a JSON template (templates/tts/<name>.json): the
// URL, headers and body, rendered with inja from the request's text, voice, model and format.
// The template is read for each request, so edits take effect at once. The reply is a sound
// file in any format libsndfile reads.
class AUDIO2_STREAM_PUBLIC HttpTemplateEngine : public TtsEngine
{
public:
  explicit HttpTemplateEngine(std::filesystem::path template_path);

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::optional<std::string> synthesize(
    const TtsParams & params, const FormatCallback & on_format,
    const AudioCallback & on_audio, const std::atomic<bool> & stop) override;
  // Each request has its own connection
  bool thread_safe() const override {return true;}

private:
  std::filesystem::path template_path_;
};

// Pass a sound file held in memory to on_format and on_audio, as 32-bit float
AUDIO2_STREAM_PUBLIC
std::optional<std::string> decode_sound_file(
  const std::vector<uint8_t> & file, const TtsEngine::FormatCallback & on_format,
  const TtsEngine::AudioCallback & on_audio, const std::atomic<bool> & stop);

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM_BUILTINTTSENGINES_HPP
