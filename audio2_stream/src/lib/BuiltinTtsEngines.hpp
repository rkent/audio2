#ifndef AUDIO2_STREAM_BUILTINTTSENGINES_HPP
#define AUDIO2_STREAM_BUILTINTTSENGINES_HPP

// Internal to the audio2_stream library; not installed.
//
// The text-to-speech providers built into audio2_stream: espeak, piper, and HTTP templates.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/TtsEngine.hpp"
#include "audio2_stream/visibility_control.hpp"

namespace audio2_stream
{

// Parses a WAV file as it arrives, in pieces of any size, passing on its format and then its
// audio in whole frames. Handles PCM (16 or 32 bits), 32-bit float, and the extensible forms
// of both, which covers what speech programs write.
class AUDIO2_STREAM_PUBLIC WavStreamParser
{
public:
  WavStreamParser(TtsEngine::FormatCallback on_format, TtsEngine::AudioCallback on_audio);

  // Returns false once parsing has stopped: a callback returned false, or the data is not a
  // WAV file this can read (error() then says why)
  bool feed(const uint8_t * data, std::size_t size);
  const std::optional<std::string> & error() const {return error_;}
  bool has_format() const {return frame_bytes_ > 0;}

private:
  bool parse_header();
  bool fail(std::string message);
  bool emit(const uint8_t * data, std::size_t size);

  TtsEngine::FormatCallback on_format_;
  TtsEngine::AudioCallback on_audio_;
  std::optional<std::string> error_;
  bool stopped_ = false;
  // Bytes before the audio, kept until the header has been parsed
  std::vector<uint8_t> header_;
  std::optional<TtsAudioFormat> format_;
  std::size_t frame_bytes_ = 0;
  // Audio bytes still to come, if the header says
  std::optional<uint64_t> data_remaining_;
  // Part of a frame, kept until the rest arrives
  std::vector<uint8_t> partial_;
};

// Runs a program with input on its stdin, passing its stdout to on_output as it arrives, until
// the program exits, on_output returns false, or stop is set. Then the program is terminated if
// it is still running. wake_seq is changed by the engine's wake(), so a stop is seen while
// waiting for output. Returns an error message if the program could not be run;
// exit_code is set if it ran.
AUDIO2_STREAM_PUBLIC
std::optional<std::string> run_program_streaming(
  const std::vector<std::string> & argv,
  const std::string & input,
  const std::function<bool(const uint8_t * data, std::size_t size)> & on_output,
  const std::atomic<bool> & stop,
  std::atomic<uint32_t> & wake_seq,
  std::optional<int> & exit_code);

// Base for engines that run a program for each request. Requests share no state, so they may
// run at once.
class AUDIO2_STREAM_PUBLIC ProgramEngine : public TtsEngine
{
public:
  bool thread_safe() const override {return true;}
  void wake() override;

protected:
  std::atomic<uint32_t> wake_seq_{0};
};

// espeak-ng (or espeak), which writes a WAV file to stdout as it speaks
class AUDIO2_STREAM_PUBLIC EspeakEngine : public ProgramEngine
{
public:
  // programs are tried in order until one starts
  explicit EspeakEngine(std::vector<std::string> programs = {"espeak-ng", "espeak"});

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::optional<std::string> synthesize(
    const TtsParams & params, const FormatCallback & on_format,
    const AudioCallback & on_audio, const std::atomic<bool> & stop) override;

private:
  std::vector<std::string> programs_;
};

// piper, which writes 16-bit mono audio to stdout as it speaks, at a rate set by the voice
class AUDIO2_STREAM_PUBLIC PiperEngine : public ProgramEngine
{
public:
  static constexpr const char * DEFAULT_VOICE = "en_US-amy-medium";

  // command is the program and any arguments before the ones for the request
  explicit PiperEngine(std::vector<std::string> command = {"piper"});

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  std::optional<std::string> synthesize(
    const TtsParams & params, const FormatCallback & on_format,
    const AudioCallback & on_audio, const std::atomic<bool> & stop) override;

  // The samplerate piper uses for a voice: 16000 Hz for "low" voices, otherwise 22050 Hz
  static int samplerate_for_voice(const std::string & voice);

private:
  std::vector<std::string> command_;
};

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
