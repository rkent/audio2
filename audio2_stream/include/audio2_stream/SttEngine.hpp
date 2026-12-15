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

#ifndef AUDIO2_STREAM__STTENGINE_HPP_
#define AUDIO2_STREAM__STTENGINE_HPP_

// Interface for speech-to-text engines used by audio2_stt_node (doc/stt_engine.md).
//
// An engine is selected by provider name. Engines are pluginlib classes derived from
// audio2_stream::SttEngine, exported with a plugin description file
// (pluginlib_export_plugin_description_file(audio2_stream plugins.xml)). The class's lookup name
// in that file (the "name" attribute) is the provider name, and may contain only letters,
// digits, '-' and '_'. Plugin packages link to audio2_stream::stt_engine, which provides this
// header and rclcpp.
//
// The node creates one instance of each engine when it starts and keeps it until it exits.
//
// The node sends an engine continuous audio, one session for each audio stream, as it arrives.
// Finding the speech in it (segmentation, voice activity detection) is the engine's job: an
// engine knows best how much audio it needs, and whether it can transcribe as speech goes on.

#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace audio2_stream
{

// The audio an engine wants: 32-bit float samples, nominally -1.0 to 1.0, interleaved by
// channel. The node converts the stream's audio to this rate and channel count.
struct SttInputFormat
{
  int samplerate = 16000;
  int channels = 1;
};

// Options for a session. Each may be empty, for the engine's default; their meaning is up to
// the engine.
struct SttParams
{
  // Model to use, such as a model name or file
  std::string model;
  // Language of the speech, such as "en"; empty for the engine's default or to detect it
  std::string language;
  // Description of the audio stream (StreamHeader.description), for logging
  std::string description;
  // Text to prime recognition with, such as names and words that may come up, or the end of
  // earlier speech; empty (or no function) for none. It can change while a session runs, so an
  // engine that uses it calls it again for each piece of speech, from the session's thread.
  std::function<std::string()> prompt;
};

// Text an engine recognized
struct SttTranscript
{
  std::string text;
  // False for a partial result: a guess at speech still going on, which a later result
  // (partial or final) for the same speech replaces. True when the speech is complete; text
  // after it is new speech.
  bool is_final = true;
  // When the speech starts and ends, in seconds from the start of the session's audio
  double start_seconds = 0.0;
  double end_seconds = 0.0;
  // Language of the text, such as "en", if the engine knows it
  std::string language;
  // From 0 to 1, or negative if the engine does not say
  float confidence = -1.0f;
};

// The transcription of one audio stream. All calls come from one thread, other than the node's
// executor, in order: any number of feed(), then finish() unless the session is abandoned
// (the node is shutting down).
class SttSession
{
public:
  virtual ~SttSession() = default;

  // Audio in the engine's input_format(): frames frames, following the previous ones. May
  // block, for example to transcribe speech that has ended, and deliver results through the
  // session's result callback. Returns an error message on failure; the session then ends.
  virtual std::optional<std::string> feed(const float * samples, std::size_t frames) = 0;

  // The stream has ended: transcribe any speech left, deliver its results, and return.
  virtual std::optional<std::string> finish() = 0;
};

class SttEngine
{
public:
  virtual ~SttEngine() = default;

  // Called by a session with each result, from the thread calling feed() or finish()
  using ResultCallback = std::function<void (const SttTranscript & transcript)>;

  // Prepare the engine, for example by loading models. Called once, on first use (or at
  // startup if the engine is preloaded), from a thread other than the node's executor.
  // name is the provider name the engine was loaded as; parameters an engine declares on node
  // should start with it ("name.parameter"). Keep the constructor cheap: every installed
  // engine is constructed when the node starts. Returns an error message on failure;
  // initialization is then retried on a later stream.
  virtual std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) = 0;

  // The audio format sessions take. Called after initialize() succeeds.
  virtual SttInputFormat input_format() const = 0;

  // Start transcribing one audio stream. stop is set when the node is shutting down; a session
  // should then return from feed() or finish() promptly. Unless thread_safe() is true, there is
  // never more than one session of an engine at a time: a stream waits for the one before it to
  // finish. Returns nullptr, with an error message in error, on failure.
  virtual std::unique_ptr<SttSession> start(
    const SttParams & params,
    const ResultCallback & on_result,
    const std::atomic<bool> & stop,
    std::string & error) = 0;

  // True if several sessions may run at once
  virtual bool thread_safe() const {return false;}

  // Called, possibly from another thread and at any time, after a stop flag passed to start()
  // has been set. An engine whose session waits without checking stop regularly should wake up
  // and check it.
  virtual void wake() {}
};

}  // namespace audio2_stream

#endif  // AUDIO2_STREAM__STTENGINE_HPP_
