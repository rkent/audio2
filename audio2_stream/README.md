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

## Building

From the root of your workspace:

```bash
colcon build --packages-up-to audio2_stream audio2_piper_tts audio2_espeak_tts
source install/setup.bash
```

`audio2_piper_tts` provides the `piper` text-to-speech provider, which is used when a request
names none (unless the `tts_default_provider` parameter chooses another); it needs a voice (see
its [README](../audio2_piper_tts/README.md#voices)). `audio2_espeak_tts` provides the `espeak`
provider, which is used instead, with a warning, if piper is not installed. Leave out either if
you do not need it.

## Running the play node

`launch/audio2_play.launch.py` starts `audio2_play_node` on the default audio device:

```bash
ros2 launch audio2_stream audio2_play.launch.py
```

To use a different device, pass `device_name`:

```bash
# Linux: an ALSA device name (list them with `aplay -L`)
ros2 launch audio2_stream audio2_play.launch.py device_name:=plughw:CARD=PCH,DEV=0

# Windows: part of the device's name, as shown in the Sound settings
ros2 launch audio2_stream audio2_play.launch.py device_name:=Speakers
```

| Launch argument | Default | Meaning |
|---|---|---|
| `device_name` | `default` | Playback device; `default` is the system default |
| `sample_format` | `14` | Device sample format, as a `SampleFormat` value (14 = float) |
| `stream_queue_frames` | `480` | Frames per audio chunk |
| `log_frames` | `false` | Log every audio chunk (see [Logging](#logging)) |

To see the arguments from the command line: `ros2 launch audio2_stream audio2_play.launch.py --show-args`.

### Playing something

With the node running, in another terminal (after `source install/setup.bash`):

Play a sound file, here one from the `audio2_samples` package:

```bash
ros2 topic pub --once /play_file_local audio2_stream_msgs/msg/PlayFile \
  "{path: '$(ros2 pkg prefix --share audio2_samples)/test_formats/test.wav'}"
```

Speak some text with the default provider, piper (the `audio2_piper_tts` package and its
default voice, `en_US-joe-medium`, must be installed):

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest "{text: 'Hello from audio two'}"
```

A `handle` field says what happens if other audio is playing: `0` mixes (the default), `1` mutes the others, `2` queues behind them, `3` cancels them, and `4` skips this one. For example, to say something after the current playback finishes:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest "{text: 'Next', handle: 2}"
```

See [doc/Nodes/audio2_play_node.md](doc/Nodes/audio2_play_node.md#stream-handling) for details.

Stop the node with Ctrl-C.

## Logging

By default the nodes log at info level: startup, each request, and each time a stream opens the
audio device. The library's loggers are named under `audio2_stream`:

| Logger | What it logs |
|---|---|
| `audio2_stream.stream` | Streams starting and ending, the formats they choose, device opens |
| `audio2_stream.device` | The ALSA or WASAPI backend: format fallbacks, underruns |
| `audio2_stream.file` | Sound file reading, writing and conversion |
| `audio2_stream.tts` | Text-to-speech engines, templates (`.registry`) and workers (`.worker.<name>`) |
| `audio2_stream.frames` | Every audio chunk, at debug level |

The nodes' own loggers are `audio2_play`, `audio2_capture` and `audio2_play_remote`.

To see the library's debug detail, without the per-chunk lines:

```bash
ros2 run audio2_stream audio2_play_node --ros-args --log-level audio2_stream:=debug
```

Per-chunk logging, about 100 lines a second for each stream, is off unless the node's
`log_frames` parameter is true. It can be set at startup or while the node runs:

```bash
ros2 launch audio2_stream audio2_play.launch.py log_frames:=true
ros2 param set /audio2_play_node log_frames true
```

`--log-level audio2_stream.frames:=debug` also turns it on.

## Testing

```bash
colcon test --packages-select audio2_stream
colcon test-result --verbose
```

See [TEST_README.md](TEST_README.md) for details of the tests.
