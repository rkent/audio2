# audio2_stream

ROS 2 nodes for playing and capturing audio: sound files, text-to-speech, and audio streamed
between nodes over topics. Audio devices are accessed through ALSA on Linux and WASAPI on
Windows. Sound files are read with libsndfile (WAV, FLAC, Ogg Vorbis, Ogg Opus, MP3, AIFF and
others).

## Nodes

| Node | Purpose |
|---|---|
| [`audio2_play_node`](doc/Nodes/audio2_play_node.md) | Plays sound files, text-to-speech requests and streamed audio on an audio device |
| [`audio2_capture_node`](doc/Nodes/audio2_capture_node.md) | Captures audio from a device and publishes it as a stream |
| [`audio2_play_remote_node`](doc/Nodes/audio2_play_remote_node.md) | Streams a sound file over a topic, for another node to play |
| [`audio2_record_node`](doc/Nodes/audio2_record_node.md) | Records streamed audio, such as a microphone, to sound files |
| [`audio2_stt_node`](doc/Nodes/audio2_stt_node.md) | Transcribes streamed audio, such as a microphone, with a speech-to-text engine plugin |
| [`audio2_tts_node`](doc/Nodes/audio2_tts_node.md) | Speaks text-to-speech requests as streamed audio, for other nodes (possibly on other computers) to play or use |
| [`audio2_node`](doc/Nodes/audio2_node.md) | The play and capture nodes in one process, with the sound it plays cancelled from the captured audio (echo cancellation) |

## Building

Echo cancellation uses SpeexDSP, found with pkg-config. It has no rosdep key, so install it
yourself: `sudo apt install libspeexdsp-dev` on Debian and Ubuntu, `brew install speexdsp` on
macOS, or the conda-forge `speexdsp` package in a pixi or conda environment on Windows.

The `flite` text-to-speech provider is built in when Flite's library is found:
`sudo apt install flite1-dev` on Debian and Ubuntu. Without it the package builds as before, and
CMake says the engine is skipped. No macOS or Windows package provides the library.

From the root of your workspace:

```bash
colcon build --packages-up-to audio2_stream audio2_piper_tts audio2_espeak_tts
source install/setup.bash
```

The built-in `flite` provider is used when a request names none (unless the
`tts_default_provider` parameter chooses another), and speaks English with no other package.
`audio2_piper_tts` provides the more natural `piper` provider, which needs a voice (see its
[README](../audio2_piper_tts/README.md#voices)), and `audio2_espeak_tts` the `espeak` provider,
which speaks many languages. Leave out either if you do not need it. Where flite is not built
(macOS and Windows), the first installed of these workers is the default instead, with a warning.

## Running the play node

`launch/play.launch.py` starts `audio2_play_node` on the default audio device:

```bash
ros2 launch audio2_stream play.launch.py
```

To use a different device, pass `device_name`:

```bash
# Linux: an ALSA device name (list them with `aplay -L`)
ros2 launch audio2_stream play.launch.py device_name:=plughw:CARD=PCH,DEV=0

# Windows: part of the device's name, as shown in the Sound settings
ros2 launch audio2_stream play.launch.py device_name:=Speakers
```

| Launch argument | Default | Meaning |
|---|---|---|
| `device_name` | `default` | Playback device; `default` is the system default |
| `stream_queue_frames` | `480` | Frames per audio chunk |
| `device_period_ms` | `20.0` | Device period in milliseconds; `0` for 1024 frames at any sample rate |
| `device_buffer_periods` | `4` | Device buffer length, in periods (2 to 32) |
| `log_frames` | `false` | Log every audio chunk (see [Logging](#logging)) |

To see the arguments from the command line: `ros2 launch audio2_stream play.launch.py --show-args`.

### Playing something

With the node running, in another terminal (after `source install/setup.bash`):

Play a sound file, here one from the `audio2_samples` package:

```bash
ros2 topic pub --once /play_file_local audio2_stream_msgs/msg/PlayFile \
  "{path: '$(ros2 pkg prefix --share audio2_samples)/test_formats/test.wav'}"
```

Speak some text with the default provider, flite:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest "{text: 'Hello from audio two'}"
```

A `handle` field says what happens if other audio is playing: `0` mixes (the default), `1` mutes the others, `2` queues behind them, `3` cancels them, and `4` skips this one. For example, to say something after the current playback finishes:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest "{text: 'Next', handle: 2}"
```

See [doc/Nodes/audio2_play_node.md](doc/Nodes/audio2_play_node.md#stream-handling) for details.

To know when the audio has played, use the node's `say` and `play` actions in place of the
topics. Their result comes when the speech or file has played, or says why it did not:

```bash
ros2 action send_goal /say audio2_stream_msgs/action/Say "{text: 'Hello from audio two'}"
```

See [Actions](doc/Nodes/audio2_play_node.md#actions).

Stop the node with Ctrl-C.

## Components

The nodes are also composable components, so several can run in one process, in a component
container. Nodes there that stream audio to each other, such as a microphone and the
speech-to-text node listening to it, can pass the chunks without serializing or copying them,
if intra-process communication is on (`use_intra_process_comms`).

| Component | Node |
|---|---|
| `audio2_stream::PlayNode` | [`audio2_play_node`](doc/Nodes/audio2_play_node.md) |
| `audio2_stream::CaptureNode` | [`audio2_capture_node`](doc/Nodes/audio2_capture_node.md) |
| `audio2_stream::PlayRemoteNode` | [`audio2_play_remote_node`](doc/Nodes/audio2_play_remote_node.md) |
| `audio2_stream::RecordNode` | [`audio2_record_node`](doc/Nodes/audio2_record_node.md) |
| `audio2_stream::SttNode` | [`audio2_stt_node`](doc/Nodes/audio2_stt_node.md) |
| `audio2_stream::TtsNode` | [`audio2_tts_node`](doc/Nodes/audio2_tts_node.md) |

`launch/components.launch.py` runs the capture and speech-to-text nodes (and, with
`record:=true`, the record node) in one container:

```bash
ros2 launch audio2_stream components.launch.py provider:=whisper
ros2 topic echo /stt_result
```

Or load them into a running container yourself:

```bash
ros2 run rclcpp_components component_container_mt
ros2 component load /ComponentManager audio2_stream audio2_stream::CaptureNode \
  -e use_intra_process_comms:=true
```

Echo cancellation needs the play and capture nodes to share the audio being played, which only
the `audio2_node` program arranges, so it has no component. A component has no `~/shutdown`
service, which stops the node's own process: the container is stopped as a whole.

## Audio chunks

Nodes stream audio to each other as `audio2_stream_msgs/msg/AudioChunk` messages:

- `header`, a `std_msgs/Header`: `stamp` is when the chunk was published, by the sender's clock
  (simulated time with `use_sim_time`), and `frame_id` is the sender's `frame_id` parameter,
  such as the microphone's frame, or empty. Tools that work with stamped messages, such as
  message_filters, rosbag2 and Foxglove, find it where they expect it.
- `stream`, a `StreamHeader`: which stream the chunk is part of (`uuid`, `sequence`,
  `description`), how to mix it with other streams (`handle`, `volume`), and the format of its
  audio.
- `data`, the audio.

The format is in the stream's `encoding`, `sample_rate` and `channels`:

| `encoding` | `data` |
|---|---|
| `ENCODING_PCM_S16LE` (0) | Interleaved 16-bit signed integers, little-endian. What the nodes publish by default |
| `ENCODING_PCM_F32LE` (1) | Interleaved 32-bit floats, little-endian, full scale ±1 |
| `ENCODING_SNDFILE` (2) | A complete sound file in any format libsndfile reads, such as WAV or FLAC, which gives its own sample rate and channel count |

The raw encodings can be read by any program, without libsndfile. Nodes that publish chunks
(`audio2_capture_node`, `audio2_node`, `audio2_play_remote_node` and `audio2_tts_node`) choose
the encoding with their `chunk_encoding` parameter: `s16le` (the default), `f32le`, `wav` or
`flac`. Nodes that
receive chunks take any encoding, and a stream's chunks need not all have the same one. The last
chunk of a stream has `sequence` `SEQUENCE_EOS` and no audio.

`SttResult` has a `header` too: its `stamp` is when the speech started, and its `frame_id` is
that of the stream's chunks.

## Echo cancellation

If the microphone can hear the speakers, run `audio2_node` in place of the two nodes. It plays
like `audio2_play_node` and publishes the microphone on `capture_audio_chunks`, without the
sound it played:

```bash
ros2 launch audio2_stream play_capture.launch.py capture_device:=default
```

See [doc/Nodes/audio2_node.md](doc/Nodes/audio2_node.md).

## Recording

`audio2_record_node` saves streamed audio to files, one per stream: by default, everything on
`capture_audio_chunks` (the microphone of `audio2_capture_node` or `audio2_node`), in
`audio2_recordings/`:

```bash
ros2 run audio2_stream audio2_record_node
# Or as FLAC
ros2 launch audio2_stream record.launch.py file_pattern:='audio2_recordings/{time}.flac'
```

See [doc/Nodes/audio2_record_node.md](doc/Nodes/audio2_record_node.md).

## Speech-to-text

`audio2_stt_node` transcribes streamed audio, by default `capture_audio_chunks` (the microphone of
`audio2_capture_node` or `audio2_node`), and publishes what it hears as `SttResult` messages on
`stt_result`. Its engines are plugins: `whisper`, from `audio2_whisper_stt`, is the default;
`sherpa`, from `audio2_sherpa_stt`, runs Moonshine, streaming Zipformer and other models with
sherpa-onnx; and the built-in `level` reports bursts of sound, for testing. HTTP templates add
transcription servers that take OpenAI's request: `openai`, `groq`, `whisper_server` (whisper.cpp's
server) and `wlk` (WhisperLiveKit, served by `audio2_wlk_stt`) are installed, and others can be
added.

```bash
ros2 run audio2_stream audio2_stt_node
ros2 topic echo /stt_result
OPENAI_API_KEY=sk-... ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=openai
```

See [doc/Nodes/audio2_stt_node.md](doc/Nodes/audio2_stt_node.md), and
[doc/stt_engine.md](doc/stt_engine.md) for writing an engine.

## Audio transports

The nodes that send or receive audio chunks do so through an audio transport, which their
`audio_transport` parameter names: `ros`, the default, sends `AudioChunk` messages on topics.
`memory` carries chunks between nodes in one process, such as one component container, without
serializing them. `audio_common`, from
[audio2_audio_common](../audio2_audio_common/README.md#the-audio_common-transport), receives
audio_common's `AudioData` directly. `websocket`, from
[audio2_websocket](../audio2_websocket/README.md), streams over WebSocket connections, to and from
browsers and other programs that need not run ROS. Other transports are plugins: see
[doc/audio_transport.md](doc/audio_transport.md).

## Quality of service

The nodes that publish or subscribe to audio chunks take the QoS of those topics as parameters:
`chunk_qos_reliability` (`reliable`, the default, or `best_effort`) and `chunk_qos_depth` (100
chunks). Over a lossy link, such as Wi-Fi, `best_effort` keeps a stream current rather than
waiting for lost chunks to be sent again. The play node plays the chunks that arrive; the
speech-to-text and record nodes put silence in place of lost ones, so times stay right. A stream
whose end-of-stream chunk is lost ends after a while without chunks.

Set it on a publisher and its subscribers alike: a `reliable` subscriber receives nothing from a
`best_effort` publisher, though a `best_effort` subscriber receives from either.

```bash
ros2 run audio2_stream audio2_capture_node --ros-args -p chunk_qos_reliability:=best_effort
ros2 run audio2_stream audio2_stt_node --ros-args -p chunk_qos_reliability:=best_effort
```

## Diagnostics

Each node publishes its status on `/diagnostics` once a second (its `diagnostics_period`
parameter), as `diagnostic_msgs/DiagnosticArray`, for `rqt_runtime_monitor`, the diagnostic
aggregator or Foxglove. A status is named after its node:

| Status | Level | Values |
|---|---|---|
| `audio2_capture_node: capture` | ERROR while capture cannot start or has failed (it is retried); WARN if audio was dropped since the last report | `device`, `topic`, `sample_rate`, `channels`, `frames_dropped`, `failed_starts` |
| `audio2_play_node: playback` | ERROR while the device cannot be opened; WARN if a stream failed or audio was dropped since the last report | `device`, `streams_playing`, `streams_queued`, `goals`, `streams_failed`, `frames_dropped` |
| `audio2_stt_node: speech to text` | ERROR if no engine is installed, or it failed to initialize | `provider`, `engine` (`not loaded`, `loading`, `ready`, `failed` or `unavailable`), `topic`, `streams` |
| `audio2_record_node: recording` | OK | `topics`, `open_files` |
| `audio2_play_remote_node: remote playback` | OK | `streams`, `topics` |
| `audio2_tts_node: text to speech` | OK | `streams`, `failed streams`, `topic`, `default provider` |

Counts such as `frames_dropped` are since the last report. Audio is dropped when a stream's
queue is full: the device or the network cannot keep up. To watch:

```bash
ros2 topic echo /diagnostics
```

## Logging

By default the nodes log at info level: startup, each request, and each time a stream opens the
audio device. The library's loggers are named under `audio2_stream`:

| Logger | What it logs |
|---|---|
| `audio2_stream.stream` | Streams starting and ending, the formats they choose, device opens |
| `audio2_stream.device` | The ALSA or WASAPI backend: format fallbacks, underruns |
| `audio2_stream.file` | Sound file reading, writing and conversion |
| `audio2_stream.tts` | Text-to-speech engines, templates (`.registry`) and workers (`.worker.<name>`) |
| `audio2_stream.stt` | Speech-to-text engines (`.registry`) and HTTP templates (`.http`) |
| `audio2_stream.frames` | Every audio chunk, at debug level |

The nodes' own loggers are `audio2_play`, `audio2_capture`, `audio2_play_remote`, `audio2_record`,
`audio2_tts` and `audio2_node`.

To see the library's debug detail, without the per-chunk lines:

```bash
ros2 run audio2_stream audio2_play_node --ros-args --log-level audio2_stream:=debug
```

Per-chunk logging, about 100 lines a second for each stream, is off unless the node's
`log_frames` parameter is true. It can be set at startup or while the node runs:

```bash
ros2 launch audio2_stream play.launch.py log_frames:=true
ros2 param set /audio2_play_node log_frames true
```

`--log-level audio2_stream.frames:=debug` also turns it on.

## Testing

```bash
colcon test --packages-select audio2_stream
colcon test-result --verbose
```

See [TEST_README.md](TEST_README.md) for details of the tests.
