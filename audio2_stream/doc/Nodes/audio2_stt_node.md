# audio2_stt_node

## Description

Transcribes audio streamed as `AudioChunk` messages, such as the microphone from [`audio2_node`](audio2_node.md) or [`audio2_capture_node`](audio2_capture_node.md), with a speech-to-text engine. It publishes what it recognizes as `SttResult` messages.

Each stream (each UUID) on the topic is transcribed on its own. The node converts the audio to the format the engine takes (16 kHz mono for whisper), and sends it to the engine as it arrives. The engine finds the speech in it and transcribes it. Whisper transcribes each piece of speech once it ends, after a pause. A stream ends when its end-of-stream chunk arrives or after `idle_timeout` with no chunks. Its remaining speech is then transcribed.

Engines are plugins (see [stt_engine.md](../stt_engine.md)). Three are available:

| Provider | Package | Engine |
|---|---|---|
| `whisper` | [`audio2_whisper_stt`](../../../audio2_whisper_stt/README.md) | [whisper.cpp](https://github.com/ggml-org/whisper.cpp), with its Silero voice activity detector. The default |
| `sherpa` | [`audio2_sherpa_stt`](../../../audio2_sherpa_stt/README.md) | [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx), with a choice of models: Moonshine (its default), streaming Zipformer, which transcribes as speech goes on, and Parakeet |
| `level` | `audio2_stream` | Reports each burst of sound as `[sound 1.23 s]`, in place of words. For testing without a speech recognizer |

An engine that is not thread-safe, such as whisper, transcribes one stream at a time. Audio of other streams waits, up to 60 seconds of it.

If the engine cannot start (for example, its model is missing), the error is logged, and the stream's audio is ignored for 10 seconds. Then the engine is tried again.

## Subscriptions

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `audio_topic` (default `captured_audio_chunks`) | `audio2_stream_msgs/msg/AudioChunk` | Audio to transcribe |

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
| `is_final` | False for a partial result: speech still going on, which a later result replaces. Whisper and sherpa give partial results only with `whisper.partial_interval_s` or `sherpa.partial_interval_s` |
| `start_time`, `end_time` | When the speech started and ended: the `chunk_start_time` of the stream's first chunk, plus the speech's place in the stream |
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
| `audio_topic` | string | `"captured_audio_chunks"` | Topic of `AudioChunk` messages to transcribe |
| `stt_default_provider` | string | `"whisper"` | Engine to use. If it is empty or not installed, the first installed engine other than `level` is used, with a warning |
| `stt_model` | string | `""` | Model for the engine; its meaning is up to the engine. Empty for its default |
| `stt_language` | string | `""` | Language of the speech, such as `en`. Empty for the engine's default; whisper detects the language with a multilingual model |
| `stt_preload` | bool | `true` | Load the engine at startup, rather than when the first stream arrives |
| `idle_timeout` | double | `2.0` | A stream with no chunk for this many seconds has ended |
| `log_frames` | bool | `false` | Log every audio chunk (see [Logging](../../README.md#logging)) |

Engines declare their own parameters, named after the provider: `whisper.*` (see [audio2_whisper_stt](../../../audio2_whisper_stt/README.md#parameters)), `sherpa.*` (see [audio2_sherpa_stt](../../../audio2_sherpa_stt/README.md#parameters)) and `level.*`:

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `level.threshold_db` | double | `-40.0` | Level above which audio is sound, in dBFS |
| `level.min_silence_ms` | integer | `300` | Silence that ends a burst of sound |
| `level.min_sound_ms` | integer | `100` | Shortest burst of sound reported |

## Launch

```bash
# Transcribe the microphone of audio2_node, already running
ros2 launch audio2_stream audio2_stt.launch.py
# The microphone with echo cancellation, and its transcription, together
ros2 launch audio2 stt.launch.py
```

| Launch argument | Default | Meaning |
|---|---|---|
| `audio_topic` | `captured_audio_chunks` | Topic to transcribe |
| `provider` | `whisper` | Engine |
| `model` | empty | Model for the engine |
| `language` | empty | Language of the speech |
| `partial_interval` | empty | Seconds between partial results, for `whisper` and `sherpa`: sets `whisper.partial_interval_s` or `sherpa.partial_interval_s`. Empty for none |
| `preload` | `true` | Load the engine at startup |
| `log_frames` | `false` | Log every audio chunk |

## Example Usage

```bash
ros2 run audio2_stream audio2_stt_node
ros2 topic echo /stt_result

# Without a microphone: stream a recording onto the topic
ros2 run audio2_stream audio2_play_remote_node
ros2 topic pub --once /play_file_remote audio2_stream_msgs/msg/PlayFile \
  "{path: '$(ros2 pkg prefix whisper_cpp_vendor)/share/whisper_cpp_vendor/samples/jfk.wav', topic: captured_audio_chunks}"

# A multilingual model, transcribing German. Models are downloaded into .cache/whisper_cpp
# the first time they are used
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_model:=base -p stt_language:=de

# sherpa-onnx, with the streaming Zipformer model
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=sherpa -p stt_model:=zipformer-en
```
