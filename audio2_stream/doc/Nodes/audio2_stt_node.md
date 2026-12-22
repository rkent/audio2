# audio2_stt_node

## Description

Transcribes audio streamed as `AudioChunk` messages, such as the microphone from [`audio2_node`](audio2_node.md) or [`audio2_capture_node`](audio2_capture_node.md), with a speech-to-text engine. It publishes what it recognizes as `SttResult` messages.

Each stream (each UUID) on the topic is transcribed on its own. The node converts the audio to the format the engine takes (16 kHz mono for whisper), and sends it to the engine as it arrives. The engine finds the speech in it and transcribes it. Whisper transcribes each piece of speech once it ends, after a pause. A stream ends when its end-of-stream chunk arrives or after `idle_timeout` with no chunks. Its remaining speech is then transcribed.

Engines are plugins (see [stt_engine.md](../stt_engine.md)), or transcription servers described by HTTP templates (see [HTTP providers](#http-providers)):

| Provider | Package | Engine |
|---|---|---|
| `whisper` | [`audio2_whisper_stt`](../../../audio2_whisper_stt/README.md) | [whisper.cpp](https://github.com/ggml-org/whisper.cpp), with its Silero voice activity detector. The default |
| `sherpa` | [`audio2_sherpa_stt`](../../../audio2_sherpa_stt/README.md) | [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx), with a choice of models: Moonshine (its default), streaming Zipformer, which transcribes as speech goes on, and Parakeet |
| `openai` | `audio2_stream` (template) | OpenAI's transcription API, with `whisper-1` unless `stt_model` says otherwise. Needs `OPENAI_API_KEY` |
| `groq` | `audio2_stream` (template) | Groq's OpenAI-compatible API, with `whisper-large-v3-turbo`. Needs `GROQ_API_KEY` |
| `whisper_server` | `audio2_stream` (template) | [whisper.cpp's server](https://github.com/ggml-org/whisper.cpp/tree/master/examples/server), at `http://127.0.0.1:8080/inference` |
| `wlk` | `audio2_stream` (template) | [WhisperLiveKit](https://github.com/QuentinFuxa/WhisperLiveKit), served by [`audio2_wlk_stt`](../../../audio2_wlk_stt/README.md)'s `wlk_stt_server` at `http://127.0.0.1:8000/v1/audio/transcriptions`, with the model the server loaded |
| `level` | `audio2_stream` | Reports each burst of sound as `[sound 1.23 s]`, in place of words. For testing without a speech recognizer |

An engine that is not thread-safe, such as whisper, transcribes one stream at a time. Audio of other streams waits, up to 60 seconds of it.

If the engine cannot start (for example, its model is missing), the error is logged, and the stream's audio is ignored for 10 seconds. Then the engine is tried again.

## Subscriptions

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `audio_topic` (default `capture_audio_chunks`) | `audio2_stream_msgs/msg/AudioChunk` | Audio to transcribe |

## Publications

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `stt_result` | `audio2_stream_msgs/msg/SttResult` | Recognized text |

An `SttResult` has:

| Field | Meaning |
|---|---|
| `stream_uuid`, `description` | The audio stream, from its `StreamHeader` |
| `provider` | The engine |
| `text` | The text |
| `is_final` | False for a partial result: speech still going on, which a later result replaces. Whisper, sherpa and the HTTP providers give partial results only with `<provider>.partial_interval_s` |
| `header` | `stamp`: when the speech started. `frame_id`: the `header.frame_id` of the stream's chunks, such as the microphone's frame |
| `end_time` | When the speech ended. This and `header.stamp` are the `header.stamp` of the stream's first chunk, plus the speech's place in the stream |
| `language` | Language of the text, such as `en`, if the engine reports it |
| `confidence` | From 0 to 1, or negative if the engine does not report it. Whisper's is the mean probability of its tokens |

Each result is also logged at info level: a final result as `Heard <description>: text`, a
partial result as `Hearing <description>: text`.

## Services

| Service | Service Type | Description |
|---------|--------------|-------------|
| `~/shutdown` | `std_srvs/srv/Empty` | Stops the node, with the same cleanup as Ctrl-C |

A launch file that ends on its own can call `~/shutdown` before its `Shutdown` action: launch stops nodes with SIGINT, which Windows does not support, so there it kills them instead, skipping their cleanup (see `echo_test.launch.py` in the audio2 package).

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `audio_topic` | string | `"capture_audio_chunks"` | Topic of `AudioChunk` messages to transcribe |
| `stt_default_provider` | string | `"whisper"` | Engine to use. If it is empty or not installed, the first installed engine plugin other than `level` is used, with a warning. HTTP providers are never chosen so: each needs a server or an API key |
| `stt_model` | string | `""` | Model for the engine; its meaning is up to the engine. Empty for its default |
| `stt_language` | string | `""` | Language of the speech, such as `en`. Empty for the engine's default; whisper detects the language with a multilingual model |
| `stt_prompt` | string | `""` | Text to prime recognition with: names, unusual words or phrases that may come up, or the style of text wanted. Not read-only: a change applies to the next piece of speech, of every stream. For whisper (its `initial_prompt`) and the HTTP providers (the `prompt` field of `openai`, `groq` and `whisper_server`); other engines ignore it. See [Prompts](#prompts) |
| `stt_preload` | bool | `true` | Load the engine at startup, rather than when the first stream arrives |
| `idle_timeout` | double | `2.0` | A stream with no chunk for this many seconds has ended |
| `log_frames` | bool | `false` | Log every audio chunk (see [Logging](../../README.md#logging)) |
| `chunk_qos_reliability` | string | `"reliable"` | Reliability of the audio chunk topics: `reliable` or `best_effort`. A `reliable` subscriber receives nothing from a `best_effort` publisher. See [Quality of service](../../README.md#quality-of-service). Read-only |
| `chunk_qos_depth` | integer | `100` | Chunks kept for a subscriber that has not yet received them, at least 1. Read-only |
| `audio_transport` | string | `"ros"` | How the node receives audio chunks: `ros`, `AudioChunk` messages on topics, or an installed [audio transport](../audio_transport.md) plugin, such as `memory` (within one process, between nodes in one component container). With another transport, the topic parameters name its endpoints. Read-only |
| `diagnostics_period` | double | `1.0` | How often to publish the node's status on `/diagnostics`, in seconds; 0 for never. See [Diagnostics](../../README.md#diagnostics). Read-only |

Engines declare their own parameters, named after the provider: `whisper.*` (see [audio2_whisper_stt](../../../audio2_whisper_stt/README.md#parameters)), `sherpa.*` (see [audio2_sherpa_stt](../../../audio2_sherpa_stt/README.md#parameters)), those of [HTTP providers](#http-providers) and `level.*`:

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `level.threshold_db` | double | `-40.0` | Level above which audio is sound, in dBFS |
| `level.min_silence_ms` | integer | `300` | Silence that ends a burst of sound |
| `level.min_sound_ms` | integer | `100` | Shortest burst of sound reported |

## Prompts

Whisper takes a prompt: text it treats as coming before the speech. It then spells names and
unusual words as the prompt does, and follows its style, such as punctuation or case. Set it with
`stt_prompt`, at startup or while the node runs:

```bash
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_prompt:="Kent and the robot Rosie."
# Later, for the next thing said
ros2 param set /audio2_stt_node stt_prompt "Choose: red, green or blue."
```

The prompt is read for each piece of speech, so a robot can set it for what it expects to hear
next. Keep it short: Whisper uses at most the last 224 tokens of it. A long or misleading prompt
can make Whisper repeat it, or hear words from it that were not said.

`whisper` passes it to whisper.cpp as `initial_prompt`, and the `openai`, `groq` and
`whisper_server` templates send it as the `prompt` field. `sherpa` (which has
[hotwords](../../../audio2_sherpa_stt/README.md#hotwords) instead), `wlk` and `level` ignore it.

## HTTP providers

An HTTP provider sends each utterance to a transcription server, and publishes the text the server returns. The server is described by a template, `templates/stt/<name>.json` in this package's share directory, and the provider is named after the file. Templates are found when the node starts. A template's contents are read for each request, so edits take effect at once. An engine plugin of the same name takes precedence over a template.

The engine finds the utterances itself, with a voice activity detector, as audio arrives. Each is sent once a pause ends it, so its text arrives after the pause, plus the server's time. The utterance is sent as a 16 kHz mono WAV file, in a `multipart/form-data` POST, as OpenAI's [`/v1/audio/transcriptions`](https://platform.openai.com/docs/api-reference/audio/createTranscription) takes it. Many servers take the same request: OpenAI, Groq, whisper.cpp's server, [speaches](https://github.com/speaches-ai/speaches) and vLLM among them.

A request that fails is logged as an error, and its speech is lost. The stream goes on, and the next utterance is sent as usual.

### Voice activity detection

Two detectors are available, chosen by `<provider>.vad`:

- `silero`: the [Silero](https://github.com/snakers4/silero-vad) detector, as whisper uses it. It comes from [`audio2_whisper_stt`](../../../audio2_whisper_stt/README.md#the-silero-voice-activity-detector), and is used when that package is installed, unless `vad` says otherwise. It tells speech from other sounds.
- `energy`: built in. Any sound louder than `energy.threshold_db` is taken as speech. It needs no model, but noise as loud as speech, such as a fan, a motor or music, is sent too, at the cost of a request. Some servers then return words that were never said.

If `vad` is empty and Silero is installed but cannot start (for example, its model is not installed and cannot be downloaded), the provider uses `energy`, with a warning.

### Templates

A template is a JSON file, rendered with [inja](https://github.com/pantor/inja) for each request. `openai.json`:

```json
{
    "url": "https://api.openai.com/v1/audio/transcriptions",
    "headers": [
        "Authorization: Bearer {{ env("OPENAI_API_KEY") }}"
    ],
    "fields": {
        "model": "{{ default(model, "whisper-1") }}",
        "language": "{{ default(language, "") }}",
        "prompt": "{{ default(prompt, "") }}",
        "response_format": "{% if default(model, "whisper-1") == "whisper-1" %}verbose_json{% else %}json{% endif %}"
    },
    "reply": {
        "text": "/text",
        "language": "/language",
        "segments": "/segments"
    }
}
```

| Key | Required | Meaning |
|---|---|---|
| `url` | yes | Where to POST the request |
| `headers` | no | Extra headers, as `"Name: value"` strings. Not `Content-Type`, which the engine sets |
| `fields` | no | Form fields sent with the audio. A field whose value is empty or `null` is left out. Numbers and booleans are sent as their JSON text |
| `file_field` | no | The form field of the audio. Default `"file"` |
| `reply` | no | Where the parts of the reply are, as [JSON pointers](https://datatracker.ietf.org/doc/html/rfc6901); see below. Default `{"text": "/text"}`, for OpenAI's `{"text": "..."}` |

`reply` can say where three things are:

- `text`: the text. A reply that is not JSON (OpenAI's `response_format` `text`) is taken as the text itself.
- `language`: the language. Its name (`"english"`, as OpenAI and Groq give it) is turned into its code (`en`), from Whisper's list of languages. Without it, `SttResult.language` is `stt_language`.
- `segments`: an array of segments, each with `text`, and optionally `avg_logprob` and `no_speech_prob`, as in the `verbose_json` replies of whisper.cpp's server, Groq and OpenAI's `whisper-1`. If the reply has segments, the text is theirs, and segments the server thinks are not speech (`no_speech_prob` above `<provider>.no_speech_threshold`) are dropped. `SttResult.confidence` is the mean, over the segments kept, of `exp(avg_logprob)`: the geometric mean of the probabilities of a segment's tokens.

Text that is only Whisper's note of a sound, such as `[BLANK_AUDIO]` or `(wind blowing)`, is dropped.

`whisper_server.json` asks for `verbose_json`, and finds all three:

```json
    "fields": {
        "language": "{{ default(language, "") }}",
        "prompt": "{{ default(prompt, "") }}",
        "response_format": "verbose_json",
        "no_language_probabilities": "true",
        "temperature": "0.0"
    },
    "reply": {
        "text": "/text",
        "language": "/language",
        "segments": "/segments"
    }
```

`groq.json`, `wlk.json` and `openai.json` do the same, but `openai.json` asks for `verbose_json` only from its default model, `whisper-1`: OpenAI's `gpt-4o` transcription models accept only `json` or `text`, and reply only with the text, so with them results have no language (unless `stt_language` is set) and no confidence.

A template can use:

- `model`: the node's `stt_model` parameter, if it is set;
- `language`: the node's `stt_language` parameter, if it is set;
- `prompt`: the node's `stt_prompt` parameter, if it is set, as it is when the request is made;
- `env("NAME")`: the environment variable `NAME`, or `""` if it is not set. Keep API keys there rather than in the template.

The values are escaped for use inside JSON strings. `default(model, "...")` gives a value for a variable that is not set.

To add a provider, copy a template into `templates/stt` of the installed share directory (`$(ros2 pkg prefix audio2_stream)/share/audio2_stream/templates/stt`), or into this package's source and rebuild. Name it with letters, digits and `_` only: the command line cannot set the parameters of a provider whose name has a `-`.

### Parameters

Each HTTP provider declares these parameters, named after it (`openai.vad`, `groq.vad`, ...), when it starts. All are read-only.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `<provider>.vad` | string | `""` | Voice activity detector: `silero`, `energy`, or empty for `silero` if it is installed, else `energy` |
| `<provider>.vad_threshold` | double | `0.5` | Probability of speech above which audio is speech. Speech goes on until it falls below 0.15 less |
| `<provider>.min_silence_ms` | integer | `500` | Pause that ends an utterance. Shorter gives results sooner, but cuts sentences at pauses |
| `<provider>.min_speech_ms` | integer | `250` | Shortest speech sent |
| `<provider>.speech_pad_ms` | integer | `200` | Audio included before and after speech |
| `<provider>.max_segment_s` | double | `25.0` | Longest speech sent at once; longer speech is sent in pieces. From 1 to 600 |
| `<provider>.partial_interval_s` | double | `0.0` | While speech goes on, send it so far this often, and publish the text as a partial result (`is_final` false). 0 for only final results. Each partial result is a request for all the speech so far, which a paid service charges for |
| `<provider>.no_speech_threshold` | double | `0.6` | Segments of a reply that the server thinks are not speech, with more than this probability, are dropped. For templates whose `reply` has `segments` |
| `<provider>.timeout_s` | integer | `60` | Seconds without data from the server before a request is abandoned |
| `energy.threshold_db` | double | `-40.0` | For the `energy` detector: level above which audio is speech, in dBFS. Speech goes on until the level falls 3 dB below it |

The `silero` detector has parameters of its own (`silero.*`); see [audio2_whisper_stt](../../../audio2_whisper_stt/README.md#the-silero-voice-activity-detector).

## Launch

```bash
# Transcribe the microphone (audio2_capture_node or audio2_node), already running
ros2 launch audio2_stream stt.launch.py
# The microphone with echo cancellation, and its transcription, together
ros2 launch audio2 stt.launch.py
```

| Launch argument | Default | Meaning |
|---|---|---|
| `audio_topic` | `capture_audio_chunks` | Topic to transcribe |
| `provider` | `whisper` | Engine |
| `model` | empty | Model for the engine |
| `language` | empty | Language of the speech |
| `prompt` | empty | Text to prime recognition with (`stt_prompt`) |
| `partial_interval` | empty | Seconds between partial results, for any provider but `level`: sets `<provider>.partial_interval_s`. Empty for none |
| `preload` | `true` | Load the engine at startup |
| `log_frames` | `false` | Log every audio chunk |

## Example Usage

```bash
ros2 run audio2_stream audio2_stt_node
ros2 topic echo /stt_result

# Without a microphone: stream a recording onto the topic
ros2 run audio2_stream audio2_play_remote_node
ros2 topic pub --once /play_file_remote audio2_stream_msgs/msg/PlayFile \
  "{path: '$(ros2 pkg prefix whisper_cpp_vendor)/share/whisper_cpp_vendor/samples/jfk.wav', topic: capture_audio_chunks}"

# A multilingual model, transcribing German. Models are downloaded into .cache/whisper_cpp
# the first time they are used
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_model:=base -p stt_language:=de

# sherpa-onnx, with the streaming Zipformer model
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=sherpa -p stt_model:=zipformer-en

# OpenAI's API, with its newer model (no language or confidence in its results)
export OPENAI_API_KEY=sk-...
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=openai -p stt_model:=gpt-4o-transcribe

# whisper.cpp's server, running on this computer with a model of its own
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=whisper_server

# WhisperLiveKit, served by audio2_wlk_stt's wlk_stt_server on this computer
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=wlk
```
