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

// Tests of SherpaSttEngine with the models sherpa_onnx_vendor installs (SHERPA_ONNX_VENDOR_MODELS),
// transcribing its sample recording, LibriSpeech 1089-134686-0000: "After early nightfall the
// yellow lamps would light up here and there the squalid quarter of the brothels". The tests of
// a model that is not installed are skipped: tests download nothing.

#include <gtest/gtest.h>
#include <sndfile.h>

#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "audio2_stream/ament_index.hpp"
#include "ModelCatalog.hpp"
#include "SherpaSttEngine.hpp"

using audio2_sherpa_stt::ModelCatalog;
using audio2_sherpa_stt::ModelInfo;
using audio2_sherpa_stt::SherpaSettings;
using audio2_sherpa_stt::SherpaSttEngine;
using audio2_stream::SttParams;
using audio2_stream::SttTranscript;
namespace fs = std::filesystem;

namespace
{

constexpr int RATE = SherpaSttEngine::SAMPLERATE;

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

fs::path vendor_share()
{
  return audio2_stream::ament_index::package_share_path("sherpa_onnx_vendor");
}

std::vector<float> read_mono_16k(const std::string & path)
{
  SF_INFO info{};
  SNDFILE * file = sf_open(path.c_str(), SFM_READ, &info);
  EXPECT_NE(file, nullptr) << path;
  if (!file) {
    return {};
  }
  EXPECT_EQ(info.samplerate, RATE);
  EXPECT_EQ(info.channels, 1);
  std::vector<float> samples(static_cast<std::size_t>(info.frames));
  sf_readf_float(file, samples.data(), info.frames);
  sf_close(file);
  return samples;
}

// Results as text, for messages
std::string describe(const std::vector<SttTranscript> & results)
{
  std::string text;
  for (const auto & r : results) {
    char times[64];
    std::snprintf(times, sizeof(times), "%.2f-%.2f %s: ", r.start_seconds, r.end_seconds,
      r.is_final ? "final" : "partial");
    text += "\n  " + std::string(times) + r.text;
  }
  return text;
}

void append_silence(std::vector<float> & audio, double seconds)
{
  audio.resize(audio.size() + static_cast<std::size_t>(seconds * RATE), 0.0f);
}

// The settings to run an installed model with, or nullopt with the reason in skip
std::optional<SherpaSettings> installed_settings(const std::string & name, std::string & skip)
{
  std::string error;
  auto catalog = ModelCatalog::installed(error);
  if (!catalog) {
    skip = error;
    return std::nullopt;
  }
  const auto * model = catalog->find(name);
  const auto * vad = catalog->find(audio2_sherpa_stt::DEFAULT_VAD_MODEL);
  if (!model || !vad) {
    skip = "there is no model " + name + " in the catalog";
    return std::nullopt;
  }
  audio2_sherpa_stt::ModelSearch search;  // Installed models only: no cache, no downloads
  SherpaSettings settings;
  settings.model = *model;
  auto paths = audio2_sherpa_stt::find_model(*model, search, error);
  auto vad_paths = audio2_sherpa_stt::find_model(*vad, search, error);
  if (!paths || !vad_paths) {
    skip = "model " + name + " is not installed (build sherpa_onnx_vendor with it in "
      "-DSHERPA_ONNX_VENDOR_MODELS): " + error;
    return std::nullopt;
  }
  settings.paths = *paths;
  settings.vad_paths = *vad_paths;
  settings.threads = 2;
  return settings;
}

class SherpaEngineTest : public ::testing::TestWithParam<std::string>
{
protected:
  void SetUp() override
  {
    std::string skip;
    auto settings = installed_settings(GetParam(), skip);
    if (!settings) {
      GTEST_SKIP() << skip;
    }
    settings_ = *settings;
    sample_ = read_mono_16k(
      (vendor_share() / "samples" / "librispeech-1089-134686-0000.wav").string());
    ASSERT_FALSE(sample_.empty());
  }

  // Load the model, with partial results this often
  void load(double partial_interval_s = 0.0)
  {
    settings_.partial_interval_s = partial_interval_s;
    engine_ = std::make_unique<SherpaSttEngine>();
    auto error = engine_->load(settings_);
    ASSERT_FALSE(error.has_value()) << *error;
  }

  // Feed samples to a new session in pieces of piece samples (100 ms), then finish; return the
  // results
  std::vector<SttTranscript> transcribe(
    const std::vector<float> & samples,
    std::size_t piece = RATE / 10)
  {
    std::vector<SttTranscript> results;
    std::string error;
    auto session = engine_->start(SttParams{},
        [&results](const SttTranscript & t) {results.push_back(t);}, stop_, error);
    EXPECT_NE(session, nullptr) << error;
    if (!session) {
      return results;
    }
    for (std::size_t at = 0; at < samples.size(); at += piece) {
      const std::size_t count = std::min(piece, samples.size() - at);
      auto err = session->feed(samples.data() + at, count);
      EXPECT_FALSE(err.has_value()) << *err;
    }
    auto err = session->finish();
    EXPECT_FALSE(err.has_value()) << *err;
    return results;
  }

  static std::vector<SttTranscript> finals(const std::vector<SttTranscript> & results)
  {
    std::vector<SttTranscript> found;
    for (const auto & result : results) {
      if (result.is_final) {
        found.push_back(result);
      }
    }
    return found;
  }

  SherpaSettings settings_;
  std::unique_ptr<SherpaSttEngine> engine_;
  std::vector<float> sample_;
  std::atomic<bool> stop_{false};
};

}  // namespace

TEST_P(SherpaEngineTest, TranscribesSample)
{
  load();
  // Silence before and after, as from a microphone that is always on
  std::vector<float> audio;
  append_silence(audio, 1.0);
  audio.insert(audio.end(), sample_.begin(), sample_.end());
  append_silence(audio, 1.5);

  const auto began = std::chrono::steady_clock::now();
  auto results = transcribe(audio);
  const std::chrono::duration<double> took = std::chrono::steady_clock::now() - began;
  RecordProperty("results", describe(results));
  RecordProperty("seconds", std::to_string(took.count()));
  ASSERT_FALSE(results.empty());
  std::string text;
  for (const auto & result : results) {
    EXPECT_TRUE(result.is_final);
    // The model's language, if it knows only one; a multilingual model does not say
    EXPECT_EQ(result.language, settings_.model.languages.size() == 1 ? "en" : "");
    EXPECT_LT(result.start_seconds, result.end_seconds);
    text += result.text + " ";
  }
  EXPECT_NE(normalize(text).find("yellow lamps would light up"), std::string::npos) << text;
  // The recording's speech starts 0.7 s into it, so at 1.7 s, after the second of silence; the
  // voice activity detector starts it up to 0.35 s sooner
  EXPECT_GE(results.front().start_seconds, 1.0) << describe(results);
  EXPECT_LE(results.front().start_seconds, 1.8) << describe(results);
  const double speech_end = 1.0 + static_cast<double>(sample_.size()) / RATE;
  EXPECT_GE(results.back().end_seconds, speech_end - 1.0) << describe(results);
  EXPECT_LE(results.back().end_seconds, speech_end + 0.6) << describe(results);
}

TEST_P(SherpaEngineTest, TwoUtterances)
{
  load();
  std::vector<float> audio = sample_;
  append_silence(audio, 2.0);
  const double second_start = static_cast<double>(audio.size()) / RATE;
  audio.insert(audio.end(), sample_.begin(), sample_.end());
  append_silence(audio, 1.0);

  // In pieces of 100 ms, and all at once
  for (std::size_t piece : {std::size_t{RATE / 10}, audio.size()}) {
    auto results = transcribe(audio, piece);
    ASSERT_EQ(results.size(), 2u) << "piece " << piece << describe(results);
    for (const auto & result : results) {
      EXPECT_NE(normalize(result.text).find("yellow lamps"), std::string::npos) << result.text;
    }
    EXPECT_LT(results[0].end_seconds, second_start) << describe(results);
    EXPECT_GE(results[1].start_seconds, second_start - 0.5) << describe(results);
  }
}

TEST_P(SherpaEngineTest, SilenceGivesNothing)
{
  load();
  std::vector<float> silence;
  append_silence(silence, 3.0);
  EXPECT_TRUE(transcribe(silence).empty());
}

TEST_P(SherpaEngineTest, PartialResults)
{
  load(0.5);
  std::vector<float> audio;
  append_silence(audio, 0.5);
  audio.insert(audio.end(), sample_.begin(), sample_.end());
  append_silence(audio, 1.5);

  auto results = transcribe(audio);
  ASSERT_GE(results.size(), 3u) << describe(results);
  EXPECT_FALSE(results.front().is_final);
  EXPECT_TRUE(results.back().is_final);
  EXPECT_EQ(finals(results).size(), 1u);
  EXPECT_NE(normalize(results.back().text).find("yellow lamps"), std::string::npos)
    << results.back().text;
  // Partial results come as speech goes on, each of the speech so far
  for (std::size_t i = 1; i + 1 < results.size(); ++i) {
    EXPECT_GE(results[i].end_seconds, results[i - 1].end_seconds);
  }
}

TEST_P(SherpaEngineTest, Languages)
{
  load();
  std::string error;
  SttParams params;
  params.language = "en";
  EXPECT_NE(engine_->start(params, [](const SttTranscript &) {}, stop_, error), nullptr)
    << error;
  params.language = "xx";
  EXPECT_EQ(engine_->start(params, [](const SttTranscript &) {}, stop_, error), nullptr);
  EXPECT_NE(error.find("does not know language xx"), std::string::npos) << error;
}

TEST_P(SherpaEngineTest, Stops)
{
  load();
  std::vector<float> audio = sample_;
  stop_ = true;
  // Returns promptly, transcribing nothing more
  EXPECT_TRUE(transcribe(audio).empty());
}

INSTANTIATE_TEST_SUITE_P(
  Models, SherpaEngineTest,
  ::testing::Values("moonshine-tiny-en", "moonshine-base-en", "moonshine-v1-tiny-en",
  "zipformer-en", "zipformer-en-20m", "parakeet-tdt-v2-en", "parakeet-tdt-v3"),
  [](const ::testing::TestParamInfo<std::string> & info) {
    std::string name;
    for (char c : info.param) {
      name += std::isalnum(static_cast<unsigned char>(c)) ? c : '_';
    }
    return name;
  });

// Hotwords, on the streaming transducers. The recording ends "the squalid quarter of the
// brothels", which zipformer-en-20m hears as "brothels" only with that as a hotword.
class HotwordsTest : public SherpaEngineTest
{
protected:
  std::string transcribe_sample()
  {
    std::vector<float> audio;
    append_silence(audio, 1.0);
    audio.insert(audio.end(), sample_.begin(), sample_.end());
    append_silence(audio, 1.5);
    std::string text;
    for (const auto & result : finals(transcribe(audio))) {
      text += result.text + " ";
    }
    return normalize(text);
  }
};

TEST_P(HotwordsTest, HotwordIsHeard)
{
  load();
  const std::string greedy = transcribe_sample();
  settings_.decoding_method = "modified_beam_search";
  load();
  const std::string beam = transcribe_sample();
  // Lower case, as the model's tokens are not: the engine makes them upper case
  settings_.decoding_method = "greedy_search";
  settings_.hotwords = {"brothels"};
  load();
  EXPECT_EQ(engine_->settings().decoding_method, "modified_beam_search")
    << "hotwords need beam search";
  const std::string with_hotword = transcribe_sample();
  RecordProperty("greedy", greedy);
  RecordProperty("beam", beam);
  RecordProperty("hotword", with_hotword);
  EXPECT_NE(with_hotword.find("quarter of the brothels"), std::string::npos)
    << "greedy: " << greedy << "\nbeam: " << beam << "\nwith the hotword: " << with_hotword;
  EXPECT_NE(with_hotword.find("yellow lamps would light up"), std::string::npos) << with_hotword;
}

INSTANTIATE_TEST_SUITE_P(
  Models, HotwordsTest, ::testing::Values("zipformer-en", "zipformer-en-20m"),
  [](const ::testing::TestParamInfo<std::string> & info) {
    std::string name;
    for (char c : info.param) {
      name += std::isalnum(static_cast<unsigned char>(c)) ? c : '_';
    }
    return name;
  });

TEST(SherpaEngine, HotwordsText)
{
  const fs::path dir = fs::temp_directory_path() / "test_sherpa_hotwords";
  fs::create_directories(dir);
  const fs::path upper = dir / "upper.txt";
  const fs::path lower = dir / "lower.txt";
  const fs::path vocab = dir / "bpe.vocab";
  std::ofstream(upper) << "<blk> 0\n\xe2\x96\x81THE 1\nS 2\n";
  std::ofstream(lower) << "<blk> 0\n\xe2\x96\x81the 1\ns 2\n";
  std::ofstream(vocab) << "\xe2\x96\x81THE\t-3.0\n";

  std::string error;
  auto catalog = ModelCatalog::parse(
    "model z online-transducer\n dir z\n file encoder e.onnx\n file decoder d.onnx\n"
    " file joiner j.onnx\n file tokens t.txt\n bpe_vocab " + vocab.string() + "\n"
    "model novocab online-transducer\n dir z\n file encoder e.onnx\n file decoder d.onnx\n"
    " file joiner j.onnx\n file tokens t.txt\n"
    "model ctc online-zipformer2-ctc\n dir z\n file model m.onnx\n file tokens t.txt\n"
    " bpe_vocab " + vocab.string() + "\n", "", error);
  ASSERT_TRUE(catalog.has_value()) << error;
  const auto & z = *catalog->find("z");
  std::string text;

  // Upper case for a model whose tokens are; scores kept; blank phrases skipped
  EXPECT_EQ(audio2_sherpa_stt::hotwords_text(z, upper.string(),
    {"hey robot", "  Kent James  :2.5", ""}, text), std::nullopt);
  EXPECT_EQ(text, "HEY ROBOT\nKENT JAMES :2.5\n");
  EXPECT_EQ(audio2_sherpa_stt::hotwords_text(z, lower.string(), {"Hey Robot"}, text),
    std::nullopt);
  EXPECT_EQ(text, "Hey Robot\n");
  // None: nothing to check
  EXPECT_EQ(audio2_sherpa_stt::hotwords_text(*catalog->find("ctc"), upper.string(), {}, text),
    std::nullopt);
  EXPECT_EQ(text, "");

  auto problem = [&](const ModelInfo & model, const std::string & hotword) {
      auto result = audio2_sherpa_stt::hotwords_text(model, upper.string(), {hotword}, text);
      return result.value_or("");
    };
  EXPECT_NE(problem(*catalog->find("ctc"), "hi").find("streaming transducer"), std::string::npos);
  EXPECT_NE(problem(*catalog->find("novocab"), "hi").find("need a bpe_vocab"),
    std::string::npos);
  EXPECT_NE(problem(z, "hi :2 there").find("score must come last"), std::string::npos);
  EXPECT_NE(problem(z, ":2").find("optionally :SCORE"), std::string::npos);
  EXPECT_NE(problem(z, "hi :x").find("optionally :SCORE"), std::string::npos);
  EXPECT_NE(problem(z, "hi :-1").find("optionally :SCORE"), std::string::npos);
  ModelInfo moved = z;
  moved.bpe_vocab = (dir / "missing.vocab").string();
  EXPECT_NE(problem(moved, "hi").find("is missing"), std::string::npos);
  fs::remove_all(dir);
}

TEST(SherpaEngine, NotInitialized)
{
  SherpaSttEngine engine;
  std::atomic<bool> stop{false};
  std::string error;
  EXPECT_EQ(engine.start(SttParams{}, [](const SttTranscript &) {}, stop, error), nullptr);
  EXPECT_EQ(error, "the sherpa engine is not initialized");
}

TEST(SherpaEngine, MissingFiles)
{
  SherpaSettings settings;
  settings.model.name = "broken";
  settings.model.kind = "online-transducer";
  settings.model.dir = "/no/such/folder";
  for (const char * role : {"encoder", "decoder", "joiner", "tokens"}) {
    settings.model.files.push_back({role, std::string(role) + ".onnx", "", 0, ""});
    settings.paths[role] = std::string("/no/such/folder/") + role + ".onnx";
  }
  SherpaSttEngine engine;
  auto error = engine.load(settings);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("cannot load model broken"), std::string::npos) << *error;
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
