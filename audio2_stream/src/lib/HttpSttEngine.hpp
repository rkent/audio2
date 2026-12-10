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

#ifndef LIB__HTTPSTTENGINE_HPP_
#define LIB__HTTPSTTENGINE_HPP_

// Internal to the audio2_stream library; not installed.
//
// The speech-to-text engine of the HTTP template providers (templates/stt/*.json). Other
// providers are plugins.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/SpeechSegmenter.hpp"
#include "audio2_stream/SttEngine.hpp"
#include "audio2_stream/VoiceDetector.hpp"
#include "audio2_stream/visibility_control.hpp"
#include "curl_handles.hpp"
#include "HttpTemplateEngine.hpp"

namespace audio2_stream
{

// Settings from the engine's parameters
struct HttpSttSettings
{
  // Speech detection; segmenter.window is set from the detector
  SegmenterSettings segmenter;
  HttpLimits limits;
  // Segments of a reply that the server thinks are not speech, with more than this
  // probability (no_speech_prob), are dropped
  float no_speech_threshold = 0.6f;
};

// Where the parts of a transcription server's reply are: JSON pointers, from the template's
// "reply" object
struct ReplyFormat
{
  // The text, such as "/text" for OpenAI's {"text": "..."}
  std::string text = "/text";
  // The language, such as "/language" for a verbose_json reply; empty if the reply has none
  std::string language;
  // An array of segments, each an object with "text", and optionally "avg_logprob" and
  // "no_speech_prob", such as "/segments" for a verbose_json reply; empty if the reply has none
  std::string segments;
};

// What a transcription server heard
struct Transcription
{
  std::string text;
  // A language code, such as "en"; empty if the reply does not say
  std::string language;
  // From 0 to 1, or negative if the reply does not say
  float confidence = -1.0f;
};

// Transcribes speech with a server that takes a whole utterance and returns its text, as
// OpenAI's /v1/audio/transcriptions does. A template (templates/stt/<name>.json), rendered with
// inja from the session's model and language, gives the URL, headers and form fields of the
// request. The template is read for each request, so edits take effect at once.
//
// A voice activity detector (the parameter vad: "silero" if it is installed, else the built-in
// "energy") finds the utterances as audio arrives. Each is sent when it ends, as a 16-bit
// 16 kHz mono WAV file in a multipart/form-data POST. A request that fails is logged, and its
// speech is lost; the session goes on.
class AUDIO2_STREAM_PUBLIC HttpSttEngine : public SttEngine
{
public:
  static constexpr int SAMPLERATE = VoiceDetector::SAMPLERATE;
  using DetectorPtr = std::unique_ptr<VoiceDetector, std::function<void (VoiceDetector *)>>;

  explicit HttpSttEngine(std::filesystem::path template_path);
  ~HttpSttEngine() override;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override;
  SttInputFormat input_format() const override {return {SAMPLERATE, 1};}
  std::unique_ptr<SttSession> start(
    const SttParams & params,
    const ResultCallback & on_result,
    const std::atomic<bool> & stop,
    std::string & error) override;
  // Each session has its own detection and requests
  bool thread_safe() const override {return true;}

  // Use settings and an initialized detector, without a node (for tests)
  void configure(const HttpSttSettings & settings, DetectorPtr detector);

  // Send count samples of speech, at SAMPLERATE, to the server, and put what it heard in
  // result. Returns an error message on failure, or nullopt (with result unset) if stopped.
  std::optional<std::string> transcribe(
    const float * samples, std::size_t count, const SttParams & params,
    const std::atomic<bool> & stop, Transcription & result) const;

  // The name of the voice activity detector in use, once initialized
  const std::string & detector_name() const {return detector_name_;}

private:
  class Session;

  // Load the detector named name, or for an empty name, silero if it is installed and starts,
  // else energy
  std::optional<std::string> load_detector(rclcpp::Node & node, const std::string & name);

  std::filesystem::path template_path_;
  std::string name_;
  HttpSttSettings settings_;
  std::string detector_name_;
  // pluginlib's loader of the detector, kept as long as the detector: declared first, so it is
  // destroyed last
  std::shared_ptr<void> loader_;
  DetectorPtr detector_;
  // Handles kept between requests, with their connections, so that each utterance after the
  // first skips connecting to the server. transcribe() is const, and called by several sessions
  // at once; the pool is thread-safe.
  mutable http::CurlPool curl_pool_;
};

// A WAV file of count samples, mono, as 16-bit PCM
AUDIO2_STREAM_PUBLIC
std::vector<uint8_t> encode_wav16(const float * samples, std::size_t count, int samplerate);

// What a transcription server's reply holds, at the places format gives:
// - with segments, the text of those that are speech, joined: a segment whose no_speech_prob is
//   above no_speech_threshold is dropped. The confidence is the mean, over the segments kept, of
//   exp(avg_logprob): the geometric mean of the probabilities of a segment's tokens;
// - otherwise, the string at format.text of a JSON reply, or the reply itself if it is not JSON
//   (OpenAI's response_format "text").
// Text that is only a note of a sound that is not speech, as Whisper gives ("[BLANK_AUDIO]",
// "(wind blowing)"), is dropped. The language is turned into a code (language_code()). Returns
// an error message if a JSON reply has neither segments nor text, or the reply is not text.
AUDIO2_STREAM_PUBLIC
std::optional<std::string> parse_transcription(
  const std::vector<uint8_t> & reply, const ReplyFormat & format, float no_speech_threshold,
  Transcription & result);

}  // namespace audio2_stream

#endif  // LIB__HTTPSTTENGINE_HPP_
