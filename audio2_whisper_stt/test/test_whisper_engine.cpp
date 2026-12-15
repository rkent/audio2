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

// Tests of WhisperSttEngine with the models whisper_cpp_vendor installs, transcribing its sample
// recording (jfk.wav: "And so my fellow Americans, ask not what your country can do for you,
// ask what you can do for your country.")

#include <gtest/gtest.h>
#include <sndfile.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "audio2_stream/ament_index.hpp"
#include "ModelStore.hpp"
#include "SileroVoiceDetector.hpp"
#include "WhisperSttEngine.hpp"

using audio2_stream::SttParams;
using audio2_stream::SttTranscript;
using audio2_whisper_stt::WhisperSettings;
using audio2_whisper_stt::WhisperSttEngine;

namespace
{

// Lower case letters and single spaces only
std::string normalize(const std::string & text)
{
  std::string result;
  for (unsigned char c : text) {
    if (std::isalpha(c)) {
      result += static_cast<char>(std::tolower(c));
    } else if (!result.empty() && result.back() != ' ') {
      result += ' ';
    }
  }
  while (!result.empty() && result.back() == ' ') {
    result.pop_back();
  }
  return result;
}

std::vector<float> read_mono_16k(const std::string & path)
{
  SF_INFO info{};
  SNDFILE * file = sf_open(path.c_str(), SFM_READ, &info);
  EXPECT_NE(file, nullptr) << path;
  if (!file) {
    return {};
  }
  EXPECT_EQ(info.samplerate, 16000);
  EXPECT_EQ(info.channels, 1);
  std::vector<float> samples(static_cast<std::size_t>(info.frames));
  sf_readf_float(file, samples.data(), info.frames);
  sf_close(file);
  return samples;
}

class WhisperEngineTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    WhisperSettings settings;
    std::string error;
    // The model whisper_cpp_vendor installed: base.en unless WHISPER_VENDOR_MODEL says otherwise
    model_name_ = audio2_whisper_stt::default_model();
    auto model = WhisperSttEngine::find_model(model_name_, error);
    auto vad = WhisperSttEngine::find_model("silero-v6.2.0", error);
    if (!model || !vad) {
      // whisper_cpp_vendor installs them only if asked to; the tests download nothing
      skip_reason_ = "the models are not installed (build whisper_cpp_vendor with "
        "-DWHISPER_VENDOR_INSTALL_MODELS=ON): " + error;
      return;
    }
    engine_ = std::make_unique<WhisperSttEngine>();
    settings.model_path = *model;
    settings.model_name = model_name_;
    settings.vad_model_path = *vad;
    settings.segmenter.window = WhisperSttEngine::VAD_WINDOW;
    settings.segmenter.min_silence = 8000;
    settings.segmenter.min_speech = 4000;
    settings.segmenter.pad = 3200;
    settings.segmenter.max_speech = 25 * 16000;
    auto result = engine_->load(settings);
    ASSERT_FALSE(result.has_value()) << *result;
  }

  static void TearDownTestSuite() {engine_.reset();}

  void SetUp() override
  {
    if (!skip_reason_.empty()) {
      GTEST_SKIP() << skip_reason_;
    }
  }

  // Feed samples to a new session in pieces of 100 ms, then finish; return the results
  std::vector<SttTranscript> transcribe(
    const std::vector<float> & samples,
    const std::string & language = "",
    std::function<std::string()> prompt = nullptr)
  {
    std::vector<SttTranscript> results;
    SttParams params;
    params.language = language;
    params.prompt = std::move(prompt);
    std::string error;
    auto session = engine_->start(params,
        [&results](const SttTranscript & t) {results.push_back(t);}, stop_, error);
    EXPECT_NE(session, nullptr) << error;
    if (!session) {
      return results;
    }
    for (std::size_t at = 0; at < samples.size(); at += 1600) {
      const std::size_t count = std::min<std::size_t>(1600, samples.size() - at);
      auto err = session->feed(samples.data() + at, count);
      EXPECT_FALSE(err.has_value()) << *err;
    }
    auto err = session->finish();
    EXPECT_FALSE(err.has_value()) << *err;
    return results;
  }

  static inline std::unique_ptr<WhisperSttEngine> engine_;
  static inline std::string skip_reason_;
  static inline std::string model_name_;
  std::atomic<bool> stop_{false};
};

}  // namespace

// jfk.wav, with a second of silence before and after, as from a microphone that is always on
std::vector<float> jfk_audio()
{
  const auto path = audio2_stream::ament_index::package_share_path("whisper_cpp_vendor") /
    "samples" / "jfk.wav";
  auto samples = read_mono_16k(path.string());
  EXPECT_FALSE(samples.empty());
  std::vector<float> audio(16000, 0.0f);
  audio.insert(audio.end(), samples.begin(), samples.end());
  audio.resize(audio.size() + 16000, 0.0f);
  return audio;
}

TEST_F(WhisperEngineTest, TranscribesJfk)
{
  const auto audio = jfk_audio();
  auto results = transcribe(audio);
  ASSERT_FALSE(results.empty());
  std::string text;
  for (const auto & result : results) {
    EXPECT_TRUE(result.is_final);
    EXPECT_EQ(result.language, "en");
    EXPECT_GT(result.confidence, 0.0f);
    EXPECT_LT(result.start_seconds, result.end_seconds);
    text += result.text + " ";
  }
  EXPECT_NE(normalize(text).find("ask not what your country can do for you"), std::string::npos)
    << text;
  EXPECT_GE(results.front().start_seconds, 0.7) << "speech starts after the second of silence";
  EXPECT_LE(results.back().end_seconds, static_cast<double>(audio.size()) / 16000);
}

// The prompt is read for each piece of speech, and primes whisper without breaking it
TEST_F(WhisperEngineTest, PromptReadForEachPieceOfSpeech)
{
  int calls = 0;
  auto results = transcribe(jfk_audio(), "",
      [&calls]() {
        ++calls;
        return std::string("President Kennedy's inaugural address.");
      });
  ASSERT_FALSE(results.empty());
  EXPECT_GE(calls, static_cast<int>(results.size()));
  std::string text;
  for (const auto & result : results) {
    text += result.text + " ";
  }
  EXPECT_NE(normalize(text).find("ask not what your country can do for you"), std::string::npos)
    << text;
}

TEST_F(WhisperEngineTest, SilenceGivesNothing)
{
  std::vector<float> silence(3 * 16000, 0.0f);
  EXPECT_TRUE(transcribe(silence).empty());
}

TEST_F(WhisperEngineTest, Languages)
{
  std::string error;
  SttParams params;
  params.language = "de";
  if (model_name_.find(".en") != std::string::npos) {
    EXPECT_EQ(engine_->start(params, [](const SttTranscript &) {}, stop_, error), nullptr);
    EXPECT_NE(error.find("English only"), std::string::npos) << error;
  } else {
    EXPECT_NE(engine_->start(params, [](const SttTranscript &) {}, stop_, error), nullptr)
      << error;
  }
  params.language = "xx";
  EXPECT_EQ(engine_->start(params, [](const SttTranscript &) {}, stop_, error), nullptr);
  EXPECT_NE(error.find("does not know"), std::string::npos) << error;
}

// The voice activity detector plugin "silero": speech in the recording, and not in silence
TEST(SileroVoiceDetector, FindsSpeech)
{
  std::string error;
  auto vad = WhisperSttEngine::find_model("silero-v6.2.0", error);
  if (!vad) {
    GTEST_SKIP() << "the Silero model is not installed: " << error;
  }
  audio2_whisper_stt::SileroVoiceDetector detector;
  auto loaded = detector.load(*vad);
  ASSERT_FALSE(loaded.has_value()) << *loaded;
  const auto path = audio2_stream::ament_index::package_share_path("whisper_cpp_vendor") /
    "samples" / "jfk.wav";
  auto speech = read_mono_16k(path.string());
  ASSERT_GE(speech.size(), 16000u);
  const std::size_t window = detector.window();
  std::vector<float> audio(32 * window, 0.0f);  // About 1 s of silence, then 1 s of speech
  audio.insert(audio.end(), speech.begin(), speech.begin() + 32 * window);

  // Two sessions at once, with their own state
  auto first = detector.start(error);
  auto second = detector.start(error);
  ASSERT_NE(first, nullptr) << error;
  ASSERT_NE(second, nullptr) << error;
  std::vector<float> probabilities;
  ASSERT_FALSE(first->detect(audio.data(), audio.size(), probabilities).has_value());
  ASSERT_EQ(probabilities.size(), 64u);
  float silence_max = 0.0f;
  float speech_max = 0.0f;
  for (std::size_t i = 0; i < 32; ++i) {
    silence_max = std::max(silence_max, probabilities[i]);
    speech_max = std::max(speech_max, probabilities[32 + i]);
  }
  EXPECT_LT(silence_max, 0.2f);
  EXPECT_GT(speech_max, 0.8f);
  std::vector<float> again;
  ASSERT_FALSE(second->detect(audio.data(), audio.size(), again).has_value());
  EXPECT_EQ(again.size(), 64u);
}

TEST(WhisperModels, FindModel)
{
  std::string error;
  EXPECT_FALSE(WhisperSttEngine::find_model("no-such-model", error).has_value());
  EXPECT_NE(error.find("there is no whisper model no-such-model"), std::string::npos) << error;
  EXPECT_NE(error.find("Installed models: "), std::string::npos) << error;
  EXPECT_FALSE(WhisperSttEngine::find_model("/no/such/file.bin", error).has_value());
  EXPECT_EQ(error, "model file /no/such/file.bin does not exist");
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
