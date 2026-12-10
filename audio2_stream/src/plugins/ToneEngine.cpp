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

// A text-to-speech engine that plays a beep for each word of the text in place of speech. It
// is installed as provider "tone", for testing the engine plugin mechanism and audio output
// without a speech engine, and as an example of an engine plugin.
//
// The voice, if set, is the beep's frequency in Hz (default 440).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include "audio2_stream/TtsEngine.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace audio2_stream
{

class ToneEngine : public TtsEngine
{
public:
  static constexpr int SAMPLERATE = 8000;
  static constexpr double BEEP_SECONDS = 0.15;
  static constexpr double GAP_SECONDS = 0.05;
  // Audio is delivered in pieces of this many frames, as a streaming engine would
  static constexpr std::size_t PIECE_FRAMES = 160;
  static constexpr double AMPLITUDE = 0.25 * 32767;

  std::optional<std::string> initialize(rclcpp::Node &, const std::string &) override
  {
    return std::nullopt;
  }

  std::optional<std::string> synthesize(
    const TtsParams & params,
    const FormatCallback & on_format,
    const AudioCallback & on_audio,
    const std::atomic<bool> & stop) override
  {
    double frequency = 440.0;
    if (!params.voice.empty()) {
      try {
        frequency = std::stod(params.voice);
      } catch (const std::exception &) {
        return "voice must be a frequency in Hz, not " + params.voice;
      }
      if (!(frequency > 0 && frequency < SAMPLERATE / 2.0)) {
        return "frequency must be between 0 and " + std::to_string(SAMPLERATE / 2) + " Hz";
      }
    }

    std::istringstream words(params.text);
    std::string word;
    std::size_t word_count = 0;
    while (words >> word) {
      word_count++;
    }
    if (word_count == 0) {
      return std::string("no words to play");
    }

    // Each word is a beep followed by a gap
    const auto beep_frames = static_cast<std::size_t>(BEEP_SECONDS * SAMPLERATE);
    const auto word_frames = beep_frames + static_cast<std::size_t>(GAP_SECONDS * SAMPLERATE);
    const std::size_t total_frames = word_count * word_frames;

    if (!on_format({SAMPLERATE, 1, TtsSampleFormat::S16})) {
      return std::nullopt;
    }
    std::vector<int16_t> piece(PIECE_FRAMES);
    for (std::size_t frame = 0; frame < total_frames && !stop.load(); ) {
      std::size_t count = std::min(PIECE_FRAMES, total_frames - frame);
      for (std::size_t i = 0; i < count; i++, frame++) {
        std::size_t in_word = frame % word_frames;
        piece[i] = in_word < beep_frames ?
          static_cast<int16_t>(AMPLITUDE * std::sin(2 * M_PI * frequency * frame / SAMPLERATE)) :
          0;
      }
      if (!on_audio(piece.data(), count)) {
        break;
      }
    }
    return std::nullopt;
  }

  // Requests share no state
  bool thread_safe() const override {return true;}
};

}  // namespace audio2_stream

PLUGINLIB_EXPORT_CLASS(audio2_stream::ToneEngine, audio2_stream::TtsEngine)
