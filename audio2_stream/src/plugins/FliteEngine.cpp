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

// A text-to-speech engine using Flite (CMU's festival-lite), linked as a library. It is
// installed as provider "flite" when libflite is found at build time (Debian and Ubuntu:
// flite1-dev).
//
// The voice is one of the voices linked in (slt, kal, kal16, awb, rms, whichever were found
// at build time), or the path of a .flitevox voice file. An empty voice uses the parameter
// <name>.voice (default slt). Audio is delivered as Flite produces it, one sentence at a time.

#include <flite/flite.h>

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "audio2_stream/TtsEngine.hpp"
#include "pluginlib/class_list_macros.hpp"

// Declared by Flite's voice and language libraries, but in no installed header
extern "C" {
void usenglish_init(cst_voice * v);
cst_lexicon * cmu_lex_init(void);
#define AUDIO2_FLITE_VOICE(name) cst_voice * register_cmu_us_ ## name(const char * voxdir);
#include "flite_voices.inc"
#undef AUDIO2_FLITE_VOICE
}

namespace audio2_stream
{

namespace
{

// Flite keeps global state (the voice list, and features of the voices), so all use of it,
// from any engine instance, is serialized by this
std::mutex & flite_mutex()
{
  static std::mutex mutex;
  return mutex;
}

// The voices linked in, by short name, registered with Flite on first use. Hold flite_mutex().
const std::map<std::string, cst_voice *> & builtin_voices()
{
  static const std::map<std::string, cst_voice *> voices = [] {
      flite_init();
      // Languages for voices loaded from .flitevox files
      flite_add_lang("eng", usenglish_init, cmu_lex_init);
      flite_add_lang("usenglish", usenglish_init, cmu_lex_init);
      std::map<std::string, cst_voice *> found;
#define AUDIO2_FLITE_VOICE(name) \
  if (cst_voice * v = register_cmu_us_ ## name(nullptr)) { \
    found[#name] = v; \
    flite_add_voice(v); \
  }
#include "flite_voices.inc"  // NOLINT(build/include): included again, with another macro
#undef AUDIO2_FLITE_VOICE
      return found;
    }();
  return voices;
}

// State of one request, reached from Flite's streaming callback
struct Request
{
  Request(
    const TtsEngine::FormatCallback & format_callback,
    const TtsEngine::AudioCallback & audio_callback, const std::atomic<bool> & stop_flag)
  : on_format(&format_callback), on_audio(&audio_callback), stop(&stop_flag) {}

  const TtsEngine::FormatCallback * on_format;
  const TtsEngine::AudioCallback * on_audio;
  const std::atomic<bool> * stop;
  int samplerate = 0;
  bool format_sent = false;
  // Set when the engine should stop: requested, refused, or failed
  bool stopped = false;
  std::optional<std::string> error;
  // Frames delivered for the current utterance
  std::size_t utterance_frames = 0;

  // Deliver size samples of w from start. Returns false when synthesis should stop.
  bool deliver(const cst_wave * w, int start, int size)
  {
    if (stopped || stop->load()) {
      stopped = true;
      return false;
    }
    if (w->num_channels != 1) {
      error = "flite produced " + std::to_string(w->num_channels) + " channels, not 1";
      stopped = true;
      return false;
    }
    if (!format_sent) {
      samplerate = w->sample_rate;
      format_sent = true;
      if (!(*on_format)({samplerate, 1, TtsSampleFormat::S16})) {
        stopped = true;
        return false;
      }
    } else if (w->sample_rate != samplerate) {
      error = "flite changed sample rate from " + std::to_string(samplerate) + " to " +
        std::to_string(w->sample_rate) + " Hz";
      stopped = true;
      return false;
    }
    if (size > 0) {
      utterance_frames += static_cast<std::size_t>(size);
      if (!(*on_audio)(w->samples + start, static_cast<std::size_t>(size))) {
        stopped = true;
        return false;
      }
    }
    return true;
  }
};

extern "C" int stream_callback(
  const cst_wave * w, int start, int size, int /* last */, cst_audio_streaming_info * asi)
{
  auto * request = static_cast<Request *>(asi->userdata);
  return request->deliver(w, start, size) ? CST_AUDIO_STREAM_CONT : CST_AUDIO_STREAM_STOP;
}

}  // namespace

class FliteEngine : public TtsEngine
{
public:
  // Flite's audio is delivered in pieces of at least this many frames
  static constexpr int STREAM_FRAMES = 1024;
  // Flite's own upper bound on tokens in one utterance
  static constexpr int MAX_UTTERANCE_TOKENS = 500;

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override
  {
    const std::string parameter = name + ".voice";
    if (!node.has_parameter(parameter)) {
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.description = "Voice for requests that name none: a built-in voice, such as slt, "
        "or the path of a .flitevox file";
      desc.read_only = true;
      node.declare_parameter(parameter, std::string("slt"), desc);
    }
    const std::string voice = node.get_parameter(parameter).as_string();
    std::lock_guard lock(flite_mutex());
    if (builtin_voices().empty()) {
      return std::string("no flite voices were linked in");
    }
    cst_voice * selected = nullptr;
    if (auto error = select_voice(voice, selected)) {
      return "parameter " + parameter + ": " + *error;
    }
    default_voice_ = selected;
    return std::nullopt;
  }

  std::optional<std::string> synthesize(
    const TtsParams & params,
    const FormatCallback & on_format,
    const AudioCallback & on_audio,
    const std::atomic<bool> & stop) override
  {
    std::lock_guard lock(flite_mutex());
    cst_voice * voice = default_voice_;
    if (!params.voice.empty()) {
      if (auto error = select_voice(params.voice, voice)) {
        return error;
      }
    }

    Request request(on_format, on_audio, stop);
    cst_tokenstream * ts = ts_open_string(params.text.c_str(),
        get_param_string(voice->features, "text_whitespace", nullptr),
        get_param_string(voice->features, "text_singlecharsymbols", nullptr),
        get_param_string(voice->features, "text_prepunctuation", nullptr),
        get_param_string(voice->features, "text_postpunctuation", nullptr));
    if (ts == nullptr) {
      return std::string("flite could not read the text");
    }
    cst_breakfunc breakfunc = default_utt_break;
    if (feat_present(voice->features, "utt_break")) {
      breakfunc = val_breakfunc(feat_val(voice->features, "utt_break"));
    }

    // Split the text into utterances (about a sentence each) as flite_ts_to_speech() does, and
    // synthesize each in turn, so the first is heard before the rest are synthesized
    cst_utterance * utt = nullptr;
    cst_relation * tokens = nullptr;
    int token_count = 0;
    while (!request.stopped && !stop.load()) {
      if (utt == nullptr) {
        utt = new_utterance();
        tokens = utt_relation_create(utt, "Token");
        token_count = 0;
      }
      // An empty token is the end of the text
      const char * token = ts_eof(ts) ? "" : ts_get(ts);
      const bool at_end = token[0] == '\0';
      if (at_end || token_count > MAX_UTTERANCE_TOKENS ||
        (token_count > 0 && breakfunc(ts, token, tokens)))
      {
        // Synthesize the utterance so far; this token starts the next one
        if (token_count > 0) {
          synthesize_utterance(utt, voice, request);
        } else {
          delete_utterance(utt);
        }
        utt = nullptr;
        if (at_end) {
          break;
        }
        utt = new_utterance();
        tokens = utt_relation_create(utt, "Token");
        token_count = 0;
      }
      cst_item * t = relation_append(tokens, nullptr);
      item_set_string(t, "name", token);
      item_set_string(t, "whitespace", ts->whitespace);
      item_set_string(t, "prepunctuation", ts->prepunctuation);
      item_set_string(t, "punc", ts->postpunctuation);
      token_count++;
    }
    if (utt != nullptr) {
      delete_utterance(utt);
    }
    ts_close(ts);

    if (request.error) {
      return request.error;
    }
    if (!request.format_sent && !request.stopped && !stop.load()) {
      return std::string("flite produced no audio");
    }
    return std::nullopt;
  }

  std::vector<std::string> voices() const override
  {
    std::lock_guard lock(flite_mutex());
    std::vector<std::string> names;
    for (const auto & [name, voice] : builtin_voices()) {
      names.push_back(name);
    }
    return names;
  }

private:
  // Synthesize utt, which this deletes, streaming its audio to request. Hold flite_mutex().
  static void synthesize_utterance(cst_utterance * utt, cst_voice * voice, Request & request)
  {
    cst_audio_streaming_info * asi = new_audio_streaming_info();
    asi->min_buffsize = STREAM_FRAMES;
    asi->asc = stream_callback;
    asi->userdata = &request;
    // The utterance's features are searched before the voice's, and own asi from here on
    feat_set(utt->features, "streaming_info", audio_streaming_info_val(asi));
    request.utterance_frames = 0;
    // On failure, or when the callback stops it, this deletes utt and returns null
    utt = flite_do_synth(utt, voice, utt_synth_tokens);
    if (utt == nullptr) {
      if (!request.stopped && !request.error) {
        request.error = "flite failed to synthesize the text";
        request.stopped = true;
      }
      return;
    }
    // Every Flite voice type streams, but deliver the wave here if this one did not
    const cst_wave * w = utt_wave(utt);
    if (request.utterance_frames == 0 && w != nullptr && w->num_samples > 0) {
      request.deliver(w, 0, w->num_samples);
    }
    delete_utterance(utt);
  }

  // Set voice to the voice named name: a built-in voice, a voice already loaded, or the path
  // of a .flitevox file, which is loaded. Hold flite_mutex(). Returns an error message.
  static std::optional<std::string> select_voice(const std::string & name, cst_voice * & voice)
  {
    const auto & builtins = builtin_voices();
    if (auto it = builtins.find(name); it != builtins.end()) {
      voice = it->second;
      return std::nullopt;
    }
    // Flite's lookup also loads voices from URLs, and falls back to its first voice for an
    // unknown name; only accept a file that exists
    std::error_code error;
    if (!std::filesystem::is_regular_file(name, error)) {
      std::string known;
      for (const auto & [builtin, v] : builtins) {
        known += (known.empty() ? "" : ", ") + builtin;
      }
      return "unknown flite voice '" + name + "' (not a voice file either); built-in voices: " +
             known;
    }
    voice = flite_voice_select(name.c_str());
    if (voice == nullptr) {
      return "flite could not load the voice file " + name;
    }
    return std::nullopt;
  }

  cst_voice * default_voice_ = nullptr;
};

}  // namespace audio2_stream

PLUGINLIB_EXPORT_CLASS(audio2_stream::FliteEngine, audio2_stream::TtsEngine)
