# audio2_play_node

## Description

ROS2 node for playing audio through an audio device (ALSA on Linux, WASAPI on Windows). This node can play audio from multiple sources including local files, TTS (Text-to-Speech) requests, and audio chunks received over ROS2 topics. The node manages multiple concurrent audio streams and handles stream cleanup automatically.

## Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `tts_request` | `audio2_stream_msgs/msg/TtsRequest` | Receives TTS synthesis requests and plays the generated audio |
| `play_file_local` | `audio2_stream_msgs/msg/PlayFile` | Receives requests to play audio files locally |
| `play_audio_chunks` | `audio2_stream_msgs/msg/AudioChunk` | Receives and plays audio chunks from remote sources |

## Actions

| Action | Action Type | Description |
|--------|-------------|-------------|
| `say` | `audio2_stream_msgs/action/Say` | Speaks text, like a `TtsRequest`, and ends when the speech has played |
| `play` | `audio2_stream_msgs/action/Play` | Plays a sound file, like a `PlayFile` request, and ends when the file has played. With `loop` true it plays until the goal is cancelled |

The topics are fire and forget; use an action when you need to know that the audio has played: to wait for the robot to finish speaking before it listens, say, or to say one thing after another. Each goal plays as its own stream, with its `handle` applied as in [Stream Handling](#stream-handling).

Feedback reports the goal's state: `QUEUED` (waiting for other streams, with `HANDLE_QUEUE`), then `PLAYING` once it starts. The result has a `status` and, for every status but `DONE`, a `message` saying why:

| Result `status` | Goal status | When |
|-----------------|-------------|------|
| `DONE` | succeeded | The audio played to the end. The goal ends once the audio has been written to the device, after a brief silence that follows it |
| `CANCELED` | canceled | The client cancelled the goal. Audio already sent to the device plays out |
| `STOPPED` | aborted | Another request stopped it: a stream with `HANDLE_CANCEL`, or a `PlayFile` with `PLAY_STOP` for the same path |
| `IGNORED` | aborted | Not played: its handle was `HANDLE_IGNORE` and other streams were playing |
| `FAILED` | aborted | A bad request (empty text, an unknown provider, an empty path), or an error while playing: a file that cannot be read, a text-to-speech engine that fails, an audio device error |

Every goal is accepted; a bad request ends at once as `FAILED`. Goals still running when the node stops end as `FAILED`.

## Services

| Service | Service Type | Description |
|---------|--------------|-------------|
| `~/shutdown` | `std_srvs/srv/Empty` | Stops the node, with the same cleanup as Ctrl-C |

A launch file that ends on its own can call `~/shutdown` before its `Shutdown` action: launch stops nodes with SIGINT, which Windows does not support, so there it kills them instead, skipping their cleanup (see `echo_test.launch.py` in the audio2 package).

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `device_name` | string | `"default"` | Audio device for playback. Linux: ALSA device name. Windows: `"default"` for the default endpoint, or part of a device's friendly name, or its endpoint ID |
| `stream_queue_frames` | integer | `480` | Number of frames per audio chunk in the stream |
| `device_period_ms` | double | `20.0` | Period of the playback device in milliseconds, converted to frames at the stream's sample rate. 20 ms is a whole number of frames at the usual rates (882 at 44.1 kHz, 441 at 22.05 kHz), which ALSA's `plug` needs to convert rates exactly: otherwise the audio plays slightly fast or slow, and echo cancellation fails (see [Audio on Linux](../../../audio2/doc/linux_audio.md#the-period-and-buffer-of-dsnoop-and-dmix)). `0` uses 1024 frames at any rate. The device may round it, and a sound server (PipeWire, PulseAudio) behind the `default` device may ignore it |
| `device_buffer_periods` | integer | `4` | Buffer of the playback device, in periods (2 to 32). Longer buffers resist underruns but add latency |
| `tts_preload` | string array | `[]` | Text-to-speech engines (plugins or workers) to initialize at startup (in the background), by provider name. Other engines are initialized on first use. Read-only |
| `tts_default_provider` | string | `flite` | Text-to-speech provider for requests that name none. If it is empty or not installed, a warning is logged and the first installed worker in name order is used. Read-only |
| `tts_worker_start_timeout` | double | `60.0` | Seconds a text-to-speech worker may take from starting until it is ready (its models loaded). Read-only |
| `log_frames` | bool | `false` | Log every audio chunk (debug output of the `audio2_stream.frames` logger), about 100 lines a second for each stream. For debugging; can be changed while the node runs. See [Logging](../../README.md#logging) |
| `chunk_qos_reliability` | string | `"reliable"` | Reliability of the audio chunk topics: `reliable` or `best_effort`. A `reliable` subscriber receives nothing from a `best_effort` publisher. See [Quality of service](../../README.md#quality-of-service). Read-only |
| `chunk_qos_depth` | integer | `100` | Chunks kept for a subscriber that has not yet received them, at least 1. Read-only |
| `audio_transport` | string | `"ros"` | How the node receives audio chunks: `ros`, `AudioChunk` messages on topics, or an installed [audio transport](../audio_transport.md) plugin, such as `memory` (within one process, between nodes in one component container). With another transport, the topic parameters name its endpoints. Read-only |
| `diagnostics_period` | double | `1.0` | How often to publish the node's status on `/diagnostics`, in seconds; 0 for never. See [Diagnostics](../../README.md#diagnostics). Read-only |

## Text-to-Speech Providers

`TtsRequest.provider.name` selects how the text is spoken. It may contain only letters, digits, `-` and `_`. Names are looked up in this order:

1. **Engine plugins:** pluginlib classes derived from `audio2_stream::TtsEngine` ([`TtsEngine.hpp`](../../include/audio2_stream/TtsEngine.hpp)), from any installed package. The provider name is the class's lookup name in the package's plugin description file. Each engine is created when the node starts and initialized (for example, loading its models) once, on first use or at startup if listed in `tts_preload`. Engines deliver audio as they produce it, and are used by one stream at a time unless they declare themselves thread-safe. `audio2_stream` installs `tone`, which plays a beep per word (the voice, if set, is the frequency in Hz) for testing audio output without a speech engine, and, when Flite's library is found at build time (Debian and Ubuntu: `flite1-dev`), `flite` (see [The flite provider](#the-flite-provider)). [`audio2_sherpa_stt`](../../../audio2_sherpa_stt/README.md#speech-synthesis) installs `sherpa`, Kyutai's Pocket TTS with sherpa-onnx, which speaks like a recording: one of its voices (`alba`, `marius`, `javert`) or a WAV file of your own.
2. **Workers:** programs registered by any installed package in the ament resource index (type `audio2_stream_tts_workers`), which the node starts once and keeps running, sending requests over their stdin and reading audio from their stdout as it is produced. Suited to engines written in Python: the model loads once, and a crash in the worker cannot stop playback (it is restarted for the next request). See the [worker protocol](../tts_worker_protocol.md); the `audio2_stream_tts_worker` Python module implements the worker side. Packaged workers: `espeak` ([`audio2_espeak_tts`](../../../audio2_espeak_tts/README.md)), `piper` ([`audio2_piper_tts`](../../../audio2_piper_tts/README.md)) and `voca` ([`audio2_voca_tts`](../../../audio2_voca_tts/README.md)).
3. **HTTP templates:** `templates/tts/<name>.json` in this package's share directory, describing a request to a speech server. The reply (a sound file in any format libsndfile reads) plays once it has arrived. Templates are found when the node starts; a template's contents are read for each request.

An empty name means the default provider, set by the `tts_default_provider` parameter. Its default is `flite` (`TtsEngineRegistry::DEFAULT_PROVIDER`, the built-in engine; see [The flite provider](#the-flite-provider)). If the parameter is an empty string or names a provider that is not installed (as `flite` is not where Flite's library was missing at build time, such as macOS and Windows), the node logs a warning at startup and uses the first installed worker in name order instead; plugins and HTTP templates are never chosen that way, since `tone` beeps rather than speaks, and each template needs a server or an API key. The node logs its choice at startup. If there is no default (no worker is installed to fall back to, which is logged as an error at startup), a request with no provider name is rejected.

A request with empty text, an invalid provider name or an unknown provider is rejected with an error before any stream is created, so it does not affect streams already playing.

A plugin package links to `audio2_stream::tts_engine` and exports its classes with `pluginlib_export_plugin_description_file(audio2_stream plugins.xml)`; see [`ToneEngine.cpp`](../../src/plugins/ToneEngine.cpp) and [`plugins.xml`](../../plugins.xml).

### The flite provider

`flite` speaks with [Flite](http://cmuflite.org) (CMU's festival-lite), linked into the plugin as a library: no server or model download, small and fast, English only, and plainer speech than piper. It is built when CMake finds Flite's headers, `libflite`, `libflite_usenglish`, `libflite_cmulex` and at least one of the voice libraries; on Debian and Ubuntu, `flite1-dev` provides them all, and `apt_requirements.txt` lists it. Otherwise CMake logs that the engine is not built, and the provider is not installed.

| Voice | Meaning |
|---|---|
| `slt` | US English female, 16 kHz (the default) |
| `rms`, `awb` | US English male, and Scottish English male, 16 kHz |
| `kal16`, `kal` | US English male diphone voices, 16 kHz and 8 kHz: robotic, but the fastest |
| a path to a `.flitevox` file | A voice loaded from that file on first use, and kept |

An empty voice uses the `flite.voice` parameter (read-only, default `slt`), which the engine declares on the node when it initializes. An unknown voice is an error. The text is split into utterances of about a sentence each, and each one plays as it is synthesized. Requests are serialized, across all streams, as Flite is not thread-safe.

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello from flite.', provider: {name: 'flite', voice: 'rms'}}"
```

## Stream Handling

Each stream carries a `handle` (in `PlayFile`, `TtsRequest`, the goals of the `say` and `play` actions, and the `StreamHeader` of each `AudioChunk`) that says what happens when it arrives while other streams are playing. Values are the `StreamHeader.HANDLE_*` constants:

| Value | Name | Behavior |
|-------|------|----------|
| `0` | `HANDLE_MIX` (default) | Play at once, mixed with the other streams |
| `1` | `HANDLE_MUTE` | Play at once and silence all older streams while this one plays. Muted streams keep running (their audio is replaced by silence, not paused) and become audible again when it ends |
| `2` | `HANDLE_QUEUE` | Wait until all playing and earlier queued streams have finished, then play. Chunks of a queued chunk stream are buffered until it starts |
| `3` | `HANDLE_CANCEL` | Stop all playing and queued streams, then play. Later chunks of cancelled chunk streams are discarded |
| `4` | `HANDLE_IGNORE` | Do not play if any stream is playing or queued. Later chunks of an ignored chunk stream are discarded |

An unknown value is treated as `HANDLE_MIX`, with a warning. A chunk stream's handle is taken from its first chunk.

## Looping and Stopping Files

`PlayFile.play_type` says what to do with the file at `path`:

| Value | Name | Behavior |
|-------|------|----------|
| `0` | `PLAY_ONCE` (default) | Play the file once |
| `1` | `PLAY_LOOP` | Play the file over and over until it is stopped |
| `2` | `PLAY_STOP` | Stop every playing or queued stream of the file at `path` (the same path string). Audio already sent to the device plays out |

An unknown value plays the file once, with a warning. A looping stream never finishes by itself, so streams queued behind it (`HANDLE_QUEUE`) wait until it is stopped.

## Example Usage

```bash
# Run with default parameters
ros2 run audio2_stream audio2_play_node

# Run with a custom ALSA device (Linux)
ros2 run audio2_stream audio2_play_node --ros-args \
  -p device_name:="plughw:CARD=PCH,DEV=0"

# Run on a specific Windows output, matched by part of its name
ros2 run audio2_stream audio2_play_node --ros-args \
  -p device_name:="Speakers"

# Run with custom queue size
ros2 run audio2_stream audio2_play_node --ros-args \
  -p stream_queue_frames:=1024

# Test TTS playback (needs audio2_piper_tts)
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello world', provider: {name: 'piper', voice: 'en_US-joe-medium'}}"

# Test the flite engine plugin (built when flite1-dev is installed)
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello world', provider: {name: 'flite'}}"

# Test the tone engine plugin
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'one two three', provider: {name: 'tone'}}"

# Test file playback
ros2 topic pub --once /play_file_local audio2_stream_msgs/msg/PlayFile \
  "{path: '/path/to/audio.wav'}"

# Play a file in a loop, then stop it
ros2 topic pub --once /play_file_local audio2_stream_msgs/msg/PlayFile \
  "{path: '/path/to/audio.wav', play_type: 1}"
ros2 topic pub --once /play_file_local audio2_stream_msgs/msg/PlayFile \
  "{path: '/path/to/audio.wav', play_type: 2}"

# Play a file after any current playback finishes
ros2 topic pub --once /play_file_local audio2_stream_msgs/msg/PlayFile \
  "{path: '/path/to/audio.wav', handle: 2}"

# Speak, and wait until the speech has played (shows feedback and the result)
ros2 action send_goal --feedback /say audio2_stream_msgs/action/Say \
  "{text: 'one two three', provider: {name: 'tone'}}"

# Play a file, and wait until it has played
ros2 action send_goal /play audio2_stream_msgs/action/Play "{path: '/path/to/audio.wav'}"
```

## Notes

- The node pre-opens the audio device to reduce latency on first playback
- On Windows, WASAPI shared mode converts any sample rate and channel count to the device mix format. An unknown `device_name` logs the available device names
- Multiple audio streams can play concurrently, managed by unique UUIDs. See [Stream Handling](#stream-handling)
- The node automatically handles format conversions for TTS sources
- Finished audio streams are automatically cleaned up every 20ms
- Audio is played as float. A device that cannot play float is opened with 32-bit or 16-bit integer samples instead, and the audio is converted for it
