# audio2_tts_node

## Description

Speaks the text of `TtsRequest` messages with a text-to-speech engine, as [`audio2_play_node`](audio2_play_node.md) does, but sends the speech as a stream of audio chunks through an [audio transport](../audio_transport.md) instead of playing it on a device. The node needs no audio device. Uses:

- **Speaking on another computer.** An `audio2_play_node` there plays the chunks from its `play_audio_chunks` topic, which is where this node sends them by default.
- **Speaking on several speakers at once.** Every `audio2_play_node` that receives the topic plays the same speech, synthesized once.
- **Speech for receivers that are not speakers.** For example, `audio2_stt_node` (a test of speech-to-text with no microphone or speaker), `audio2_record_node`, or a browser over the `websocket` transport.

When synthesis is only too slow for the computer with the speaker, an HTTP text-to-speech provider of `audio2_play_node` can also send it to a server elsewhere (see [Text-to-Speech Providers](audio2_play_node.md#text-to-speech-providers)).

## Publishers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `tts_topic` parameter (default `play_audio_chunks`) | `audio2_stream_msgs/msg/AudioChunk` | The speech of each request, as one stream of chunks. With another `audio_transport`, the endpoint the chunks are sent to |

## Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `tts_request_remote` | `audio2_stream_msgs/msg/TtsRequest` | Text to speak, its provider, and its `handle` |

The topic is not `tts_request`, where `audio2_play_node` listens: with both nodes running, a request there would be both played and sent. Remap it to change this.

## Services

| Service | Service Type | Description |
|---------|--------------|-------------|
| `~/shutdown` | `std_srvs/srv/Empty` | Stops the node, with the same cleanup as Ctrl-C |

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `tts_topic` | string | `"play_audio_chunks"` | Topic the speech is sent to; with another `audio_transport`, its endpoint. Opened when the node starts, so that receivers have found it before the first request. Not empty. Read-only |
| `stream_queue_frames` | integer | `480` | Number of frames per audio chunk in the stream |
| `chunk_encoding` | string | `"s16le"` | How the audio of the published chunks is encoded (`stream.encoding`): `s16le`, `f32le`, `wav` or `flac`. See [Audio chunks](../../README.md#audio-chunks). Read-only |
| `frame_id` | string | `""` | The `header.frame_id` of the published chunks, such as the frame of the speaker they are played on. Empty for none. Read-only |
| `tts_preload` | string array | `[]` | Text-to-speech engines to initialize at startup (in the background), by provider name. Other engines are initialized on first use. Read-only |
| `tts_default_provider` | string | `flite` | Text-to-speech provider for requests that name none. If it is empty or not installed, a warning is logged and the first installed worker in name order is used. Read-only |
| `tts_worker_start_timeout` | double | `60.0` | Seconds a text-to-speech worker may take from starting until it is ready (its models loaded). Read-only |
| `log_frames` | bool | `false` | Log every audio chunk (debug output of the `audio2_stream.frames` logger). For debugging; can be changed while the node runs. See [Logging](../../README.md#logging) |
| `chunk_qos_reliability` | string | `"reliable"` | Reliability of the audio chunk topic: `reliable` or `best_effort`. See [Quality of service](../../README.md#quality-of-service). Read-only |
| `chunk_qos_depth` | integer | `100` | Chunks kept for a subscriber that has not yet received them, at least 1. Read-only |
| `audio_transport` | string | `"ros"` | How the node sends audio chunks: `ros`, `AudioChunk` messages on topics, or an installed [audio transport](../audio_transport.md) plugin. Read-only |
| `diagnostics_period` | double | `1.0` | How often to publish the node's status on `/diagnostics`, in seconds; 0 for never. See [Diagnostics](../../README.md#diagnostics). Read-only |

Providers are found and chosen as in `audio2_play_node`: see its [Text-to-Speech Providers](audio2_play_node.md#text-to-speech-providers). A request with empty text, an invalid provider name or an unknown provider is logged as an error, and sends nothing.

## Streams

- Each request is a stream of its own, with its own UUID. Requests that overlap are sent at the same time, and an engine that is not thread-safe speaks them one after the other. The node does not queue, mute or cancel streams itself: the receiver does so by the request's `handle`, which is in every chunk (see `audio2_play_node`'s [Stream Handling](audio2_play_node.md#stream-handling)).
- The chunks carry the engine's own sample rate and channel count (for example 22050 Hz mono for piper), unconverted. The receiving `audio2_play_node` opens its device at that format.
- Chunks are sent at the pace the audio plays. Every stream ends with its end-of-stream chunk, also when the engine fails or the node stops, so receivers do not wait for more.
- There is no `say` action: the node knows when it has sent the speech, not when it has played.

## Diagnostics

The status `audio2_tts_node: text to speech` is OK, with values `streams` (being sent), `failed streams` (since the node started), `topic` and `default provider`.

## Example Usage

```bash
# On the computer with the speaker
ros2 run audio2_stream audio2_play_node

# Anywhere on the network
ros2 run audio2_stream audio2_tts_node --ros-args -p tts_default_provider:=piper
ros2 topic pub --once /tts_request_remote audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello from another computer.'}"

# The same with launch: launch/tts.launch.py starts the node, initializing its provider at
# startup. See its arguments with --show-args.
ros2 launch audio2_stream tts.launch.py provider:=piper

# Test speech-to-text without a microphone or speaker
ros2 run audio2_stream audio2_stt_node
ros2 run audio2_stream audio2_tts_node --ros-args -p tts_topic:=capture_audio_chunks
ros2 topic pub --once /tts_request_remote audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Testing one two three.'}"
```

`ros2 launch audio2 tts_remote.launch.py` runs both nodes, and sends one request: see the [audio2 demos](../../../audio2/README.md).
