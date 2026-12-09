#ifndef AUDIO2_WHISPER_STT__SILEROVOICEDETECTOR_HPP_
#define AUDIO2_WHISPER_STT__SILEROVOICEDETECTOR_HPP_

// The Silero voice activity detector of whisper.cpp, as voice activity detector plugin "silero"
// of audio2_stream (VoiceDetector.hpp), for engines such as the HTTP template engines. Internal
// to audio2_whisper_stt; not installed.

#include <cstddef>
#include <memory>
#include <optional>
#include <string>

#include "audio2_stream/VoiceDetector.hpp"

namespace audio2_whisper_stt
{

// Each session loads its own copy of the model (2 MB), so sessions can run at once
class SileroVoiceDetector : public audio2_stream::VoiceDetector
{
public:
  // Samples in each window, at SAMPLERATE
  static constexpr std::size_t WINDOW = 512;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::size_t window() const override {return WINDOW;}
  std::unique_ptr<audio2_stream::VoiceDetectorSession> start(std::string & error) override;

  // Use the model file at path, without a node (for tests)
  std::optional<std::string> load(const std::string & path);

private:
  std::string model_path_;
};

}  // namespace audio2_whisper_stt

#endif  // AUDIO2_WHISPER_STT__SILEROVOICEDETECTOR_HPP_
