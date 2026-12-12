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

// Tests of SherpaTtsEngine. Those that speak need the model pocket-tts-en installed by
// sherpa_onnx_vendor (SHERPA_ONNX_VENDOR_MODELS), and are skipped without it: tests download
// nothing.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "ModelCatalog.hpp"
#include "SherpaTtsEngine.hpp"

using audio2_sherpa_stt::ModelCatalog;
using audio2_sherpa_stt::SherpaTtsEngine;
using audio2_sherpa_stt::SherpaTtsSettings;
using audio2_stream::TtsAudioFormat;
using audio2_stream::TtsParams;
using audio2_stream::TtsSampleFormat;

namespace
{

constexpr const char * TEXT =
  "Hello from the sherpa engine. This sentence is long enough to come in several pieces.";

// The settings to run the installed pocket-tts-en with, or nullopt with the reason in skip
std::optional<SherpaTtsSettings> installed_settings(std::string & skip)
{
  std::string error;
  auto catalog = ModelCatalog::installed(error);
  if (!catalog) {
    skip = error;
    return std::nullopt;
  }
  const auto * model = catalog->find(audio2_sherpa_stt::DEFAULT_TTS_MODEL);
  if (!model) {
    skip = "there is no model pocket-tts-en in the catalog";
    return std::nullopt;
  }
  audio2_sherpa_stt::ModelSearch search;  // Installed models only: no cache, no downloads
  auto paths = audio2_sherpa_stt::find_model(*model, search, error);
  if (!paths) {
    skip = "model pocket-tts-en is not installed (build sherpa_onnx_vendor with it in "
      "-DSHERPA_ONNX_VENDOR_MODELS): " + error;
    return std::nullopt;
  }
  SherpaTtsSettings settings;
  settings.model = *model;
  settings.paths = *paths;
  settings.threads = 2;
  return settings;
}

// What a request gave
struct Speech
{
  std::optional<std::string> error;
  int formats = 0;
  TtsAudioFormat format;
  int pieces = 0;
  std::vector<float> samples;
};

// Synthesize params, taking audio until accept says no
Speech speak(
  SherpaTtsEngine & engine, const TtsParams & params, std::atomic<bool> & stop,
  const std::function<bool(const Speech &)> & accept = nullptr)
{
  Speech speech;
  speech.error = engine.synthesize(params,
      [&](const TtsAudioFormat & format) {
        ++speech.formats;
        speech.format = format;
        return true;
      },
      [&](const void * data, std::size_t frames) {
        ++speech.pieces;
        const auto * samples = static_cast<const float *>(data);
        speech.samples.insert(speech.samples.end(), samples, samples + frames);
        return !accept || accept(speech);
      },
      stop);
  return speech;
}

float peak(const std::vector<float> & samples)
{
  float top = 0.0f;
  for (float s : samples) {
    top = std::max(top, std::abs(s));
  }
  return top;
}

}  // namespace

class SherpaTtsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string skip;
    auto settings = installed_settings(skip);
    if (!settings) {
      GTEST_SKIP() << skip;
    }
    settings_ = *settings;
  }

  void load()
  {
    auto error = engine_.load(settings_);
    ASSERT_FALSE(error.has_value()) << *error;
  }

  SherpaTtsSettings settings_;
  SherpaTtsEngine engine_;
  std::atomic<bool> stop_{false};
};

TEST_F(SherpaTtsTest, Speaks)
{
  load();
  EXPECT_EQ(engine_.voices(), (std::vector<std::string>{"alba", "marius", "javert"}));
  TtsParams params;
  params.text = TEXT;
  const Speech speech = speak(engine_, params, stop_);
  ASSERT_FALSE(speech.error.has_value()) << *speech.error;
  EXPECT_EQ(speech.formats, 1);
  EXPECT_EQ(speech.format.samplerate, 24000);
  EXPECT_EQ(speech.format.channels, 1);
  EXPECT_EQ(speech.format.sample_format, TtsSampleFormat::F32);
  const double seconds = static_cast<double>(speech.samples.size()) / 24000.0;
  EXPECT_GT(seconds, 2.0);
  EXPECT_LT(seconds, 15.0);
  // Delivered as it is made, not all at the end
  EXPECT_GT(speech.pieces, 1);
  EXPECT_GT(peak(speech.samples), 0.05f);
}

TEST_F(SherpaTtsTest, OtherVoices)
{
  load();
  TtsParams params;
  // Long enough not to be a mumble; some voices are quiet
  params.text = "This is another voice, speaking a somewhat longer sentence.";
  params.voice = "marius";
  Speech speech = speak(engine_, params, stop_);
  ASSERT_FALSE(speech.error.has_value()) << *speech.error;
  EXPECT_GT(peak(speech.samples), 0.02f);
  EXPECT_GT(speech.samples.size(), 24000u);

  // A recording given by its path
  params.voice = settings_.paths.at("voice:javert");
  speech = speak(engine_, params, stop_);
  ASSERT_FALSE(speech.error.has_value()) << *speech.error;
  EXPECT_GT(peak(speech.samples), 0.02f);
  EXPECT_GT(speech.samples.size(), 24000u);
}

TEST_F(SherpaTtsTest, DefaultVoiceFromSettings)
{
  settings_.voice = "javert";
  load();
  settings_.voice = "no-such-voice";
  SherpaTtsEngine engine;
  auto error = engine.load(settings_);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("there is no sherpa voice no-such-voice"), std::string::npos) << *error;
}

TEST_F(SherpaTtsTest, UnknownVoiceIsAnError)
{
  load();
  TtsParams params;
  params.text = "Hello.";
  params.voice = "nobody";
  const Speech speech = speak(engine_, params, stop_);
  ASSERT_TRUE(speech.error.has_value());
  EXPECT_NE(speech.error->find("alba, marius, javert"), std::string::npos) << *speech.error;
  EXPECT_EQ(speech.formats, 0);
}

TEST_F(SherpaTtsTest, OtherModelIsAnError)
{
  load();
  TtsParams params;
  params.text = "Hello.";
  params.model = "some-other-model";
  const Speech speech = speak(engine_, params, stop_);
  ASSERT_TRUE(speech.error.has_value());
  EXPECT_EQ(speech.formats, 0);
}

TEST_F(SherpaTtsTest, StopsWhenAudioIsRefused)
{
  load();
  TtsParams params;
  params.text = TEXT;
  const Speech speech = speak(engine_, params, stop_, [](const Speech &) {return false;});
  EXPECT_FALSE(speech.error.has_value());
  EXPECT_EQ(speech.pieces, 1);
}

TEST_F(SherpaTtsTest, StopsWhenStopIsSet)
{
  load();
  TtsParams params;
  params.text = TEXT;
  const Speech speech = speak(engine_, params, stop_,
      [this](const Speech &) {
        stop_ = true;
        return true;
      });
  EXPECT_FALSE(speech.error.has_value());
  EXPECT_EQ(speech.pieces, 1);
}

TEST(SherpaTtsEngine, NeedsAVoice)
{
  SherpaTtsSettings settings;
  settings.model.name = "voiceless";
  settings.model.kind = "tts-pocket";
  settings.model.dir = "/no/such/folder";
  for (const char * role : {"lm_flow", "lm_main", "encoder", "decoder", "text_conditioner",
      "vocab_json", "token_scores_json"})
  {
    settings.model.files.push_back({role, std::string(role) + ".onnx", "", 0, ""});
  }
  SherpaTtsEngine engine;
  auto error = engine.load(settings);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("has no voices"), std::string::npos) << *error;
  EXPECT_TRUE(engine.voices().empty());
}

TEST(SherpaTtsEngine, SpeechRecognitionModelIsNotOne)
{
  SherpaTtsSettings settings;
  settings.model.name = "stt";
  settings.model.kind = "offline-nemo-ctc";
  settings.model.dir = "/no/such/folder";
  settings.model.files.push_back({"model", "model.onnx", "", 0, ""});
  settings.model.files.push_back({"tokens", "tokens.txt", "", 0, ""});
  SherpaTtsEngine engine;
  auto error = engine.load(settings);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("not a speech synthesis model"), std::string::npos) << *error;
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
