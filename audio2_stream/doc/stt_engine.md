# Speech-to-text engines

`audio2_stt_node` transcribes audio with an engine: a pluginlib plugin derived from `audio2_stream::SttEngine` ([`SttEngine.hpp`](../include/audio2_stream/SttEngine.hpp)). This page is for writing one. It follows the pattern of the text-to-speech engines of `audio2_play_node`, and shares their machinery (`EngineSlot.hpp`): one instance of each engine, initialized on first use, and retried after a failure.

These plugins exist:

- `whisper` ([`audio2_whisper_stt`](../../audio2_whisper_stt/README.md)), with whisper.cpp
- `sherpa` ([`audio2_sherpa_stt`](../../audio2_sherpa_stt/README.md)), with sherpa-onnx: both streaming models and models that transcribe whole utterances
- `level` ([`src/plugins/LevelSttEngine.cpp`](../src/plugins/LevelSttEngine.cpp)), which reports bursts of sound. It is a short, complete example

A transcription server needs no plugin: an HTTP template describes it (see [HTTP providers](Nodes/audio2_stt_node.md#http-providers)).

## What the node does, and what the engine does

The node subscribes to a topic of `AudioChunk` messages. For each stream (each UUID) it:

- decodes the chunks;
- fills lost chunks with silence;
- converts the audio to the engine's `input_format()`: any sample rate and channel count, as 32-bit float;
- feeds it to a *session* of the engine, as it arrives;
- publishes the session's results as `SttResult` messages, with their times.

The session runs in a thread of the stream's own, so a slow engine never holds up the node.

The engine finds the speech in the continuous audio: voice activity detection, and when to transcribe. Engines differ too much here for the node to do it for them. Whisper transcribes whole utterances, so it needs to know where they end. A streaming recognizer would rather have every sample at once.

## The interface

```cpp
class SttEngine
{
public:
  using ResultCallback = std::function<void (const SttTranscript & transcript)>;

  virtual std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) = 0;
  virtual SttInputFormat input_format() const = 0;
  virtual std::unique_ptr<SttSession> start(
    const SttParams & params, const ResultCallback & on_result,
    const std::atomic<bool> & stop, std::string & error) = 0;
  virtual bool thread_safe() const {return false;}
  virtual void wake() {}
};

class SttSession
{
public:
  virtual std::optional<std::string> feed(const float * samples, std::size_t frames) = 0;
  virtual std::optional<std::string> finish() = 0;
};
```

Every `std::optional<std::string>` return is an error message, or `std::nullopt` for success.

- **The constructor** runs when the node starts, for every installed engine, so keep it cheap.
- **`initialize(node, name)`** loads models. It runs once, from a thread other than the node's executor: at startup if `stt_preload` is true, else for the first stream. `name` is the provider name. Name any parameters you declare `name.parameter`, and declare them only if `node.has_parameter()` is false. A failed initialization is retried for a stream that arrives at least 10 seconds later.
- **`input_format()`** is the sample rate and channel count sessions take. It is called after `initialize()` succeeds.
- **`start()`** begins a session for one stream, or returns `nullptr` with a message in `error`:
  - `params` holds the node's `stt_model` and `stt_language` parameters, and the stream's description.
  - `params.prompt`, if set, returns the node's `stt_prompt` parameter, which can change while the session runs. An engine that can be primed with text calls it for each piece of speech, from the session's thread; others ignore it.
  - `stop` is set when the node is shutting down. A session should then return from `feed()` or `finish()` promptly.
- **`feed()`** delivers audio in order. It may block, for example while transcribing speech that has ended. Call `on_result` from within `feed()` or `finish()`, as results are ready.
- **`finish()`** means the stream has ended. Transcribe what is left, deliver it, and return. A session the node abandons at shutdown is destroyed without `finish()`.
- **`thread_safe()`**: if false, the node runs one session of the engine at a time. Streams wait their turn, and their audio queues (up to 60 s).
- **`wake()`** may be called from any thread after `stop` is set. Use it to interrupt a wait that does not check `stop`.

An `SttTranscript` has `text`, `is_final`, `start_seconds` and `end_seconds` (offsets from the start of the session's audio), `language` and `confidence` (0 to 1, or negative if unknown).

- **Final results:** set `is_final` once a piece of speech is complete. The next result is new speech.
- **Partial results:** `is_final` false is a guess at speech still going on. A later result for the same speech, partial or final, replaces it.

## Making a plugin package

`level` is the model to copy. In outline:

```cpp
#include "audio2_stream/SttEngine.hpp"
#include "pluginlib/class_list_macros.hpp"

class MyEngine : public audio2_stream::SttEngine { ... };

PLUGINLIB_EXPORT_CLASS(my_package::MyEngine, audio2_stream::SttEngine)
```

`plugins.xml`: the class's `name` is the provider name. It may contain only letters, digits, `-` and `_`.

```xml
<library path="my_engine">
  <class name="mine" type="my_package::MyEngine" base_class_type="audio2_stream::SttEngine">
    <description>...</description>
  </class>
</library>
```

`CMakeLists.txt`: link to `audio2_stream::stt_engine`, which gives the header and rclcpp, and export the description for `audio2_stream`:

```cmake
find_package(audio2_stream REQUIRED)
find_package(pluginlib REQUIRED)
add_library(my_engine SHARED src/my_engine.cpp)
target_link_libraries(my_engine PRIVATE audio2_stream::stt_engine pluginlib::pluginlib)
pluginlib_export_plugin_description_file(audio2_stream plugins.xml)
install(TARGETS my_engine LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
```

Then select it with `stt_default_provider:=mine`.

## Finding utterances

An engine that transcribes whole utterances, as whisper does, needs to find where each starts and ends. Two pieces help, both in `audio2_stream::stt_engine`:

- **[`SpeechSegmenter.hpp`](../include/audio2_stream/SpeechSegmenter.hpp)** turns the probability of speech in each window of audio into utterances (`SpeechSegment`): with hysteresis, padding before and after, a shortest and a longest utterance, and partial segments of speech still going on. It is header-only.
- **[`VoiceDetector.hpp`](../include/audio2_stream/VoiceDetector.hpp)** is the interface of a voice activity detector, which gives those probabilities. `energy`, which judges by level, is built in. Others are pluginlib plugins of `audio2_stream::VoiceDetector`, exported for `audio2_stream` as engines are: `audio2_whisper_stt` provides `silero`.

The whisper engine and the HTTP template engine ([`src/lib/HttpSttEngine.cpp`](../src/lib/HttpSttEngine.cpp)) use the segmenter. The HTTP engine loads its detector by name:

```cpp
pluginlib::ClassLoader<audio2_stream::VoiceDetector> loader(
  "audio2_stream", "audio2_stream::VoiceDetector");
auto detector = loader.createUniqueInstance("silero");  // Keep loader as long as detector
detector->initialize(node, "silero");
auto session = detector->start(error);                  // One for each stream
std::vector<float> probabilities;
session->detect(samples, frames, probabilities);        // A whole number of windows
```

A detector takes 16 kHz mono audio (`VoiceDetector::SAMPLERATE`), and gives one probability for each `window()` samples. `start()` may be called from several threads at once, so sessions must not share state that is not thread-safe.

## Other kinds of engine

Text-to-speech engines can also be programs that the node runs (workers). Speech-to-text has plugins and HTTP templates. Workers, or servers that stream (over a WebSocket), would be added to `SttEngineRegistry` too. Neither the interface above nor the node would change.
