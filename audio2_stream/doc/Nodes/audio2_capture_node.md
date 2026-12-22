# audio2_capture_node

## Description

ROS2 node for capturing audio from an audio device (ALSA on Linux, WASAPI on Windows) and publishing it as audio chunks on a ROS2 topic. The node supports configurable audio format, sample rate, and channels. Audio capture starts when the node starts (`auto_start`), or when `~/start_capture` is called. If the device cannot be opened, or capture stops by itself (for example, because a USB microphone was unplugged), the node logs an error, publishes the end of the stream, and tries to start capture again every 2 seconds until it succeeds or `~/stop_capture` is called.

## Publishers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `capture_audio_chunks` (configurable) | `audio2_stream_msgs/msg/AudioChunk` | Publishes captured audio data as chunks |

## Services

| Service | Service Type | Description |
|---------|--------------|-------------|
| `~/start_capture` | `std_srvs/srv/Trigger` | Starts capturing. If the device cannot be opened, replies with `success` false and the reason, and keeps trying every 2 seconds |
| `~/stop_capture` | `std_srvs/srv/Trigger` | Stops capturing, publishing the end of the stream, and stops any retries |
| `~/shutdown` | `std_srvs/srv/Empty` | Stops the node, with the same cleanup as Ctrl-C |

A launch file that ends on its own can call `~/shutdown` before its `Shutdown` action: launch stops nodes with SIGINT, which Windows does not support, so there it kills them instead, skipping their cleanup (see `echo_test.launch.py` in the audio2 package).

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `device_name` | string | `"default"` | Audio device for capture. Linux: ALSA device name. Windows: `"default"` for the default endpoint, or part of a device's friendly name, or its endpoint ID |
| `channels` | integer | `1` | Number of audio channels for capture |
| `samplerate` | integer | `48000` | Sample rate for audio capture (Hz) |
| `stream_queue_frames` | integer | `480` | Number of frames per audio chunk in the stream |
| `device_period_ms` | double | `20.0` | Period of the capture device in milliseconds, converted to frames at the stream's sample rate. 20 ms is a whole number of frames at the usual rates (882 at 44.1 kHz, 441 at 22.05 kHz), which ALSA's `plug` needs to convert rates exactly: otherwise the audio plays slightly fast or slow, and echo cancellation fails (see [Audio on Linux](../../../audio2/doc/linux_audio.md#the-period-and-buffer-of-dsnoop-and-dmix)). `0` uses 1024 frames at any rate. The device may round it, and a sound server (PipeWire, PulseAudio) behind the `default` device may ignore it |
| `device_buffer_periods` | integer | `4` | Buffer of the capture device, in periods (2 to 32). Longer buffers resist underruns but add latency |
| `audio_topic` | string | `"capture_audio_chunks"` | Topic name for publishing captured audio chunks |
| `chunk_encoding` | string | `"s16le"` | How the audio of the published chunks is encoded (`stream.encoding`): `s16le` (raw 16-bit PCM), `f32le` (raw 32-bit float PCM), `wav` (a WAV file with float samples in each chunk) or `flac` (a 16-bit FLAC file in each chunk). See [Audio chunks](../../README.md#audio-chunks). Read-only |
| `frame_id` | string | `""` | The `header.frame_id` of the published chunks: the frame of the microphone, for tools that place sound in space. Empty for none. Read-only |
| `auto_start` | bool | `true` | Start capturing when the node starts. If `false`, call `~/start_capture` to start |
| `handle` | integer | `0` | `StreamHeader.HANDLE_*` value sent in each chunk, telling players how to handle the captured stream relative to other streams (0 = mix, 1 = mute others, 2 = queue, 3 = cancel others, 4 = ignore if others are playing) |
| `echo_cancel` | bool | `false` (`true` in `audio2_node`) | Cancel the echo of audio played in the same process. Works only in [`audio2_node`](audio2_node.md); the standalone node warns and captures without it |
| `echo_tail_ms` | integer | `200` | Length of the echo to cancel, in milliseconds. See [audio2_node.md](audio2_node.md#parameters) |
| `echo_delay_ms` | double | `0.0` | Extra delay between playing audio and hearing it, in milliseconds. See [audio2_node.md](audio2_node.md#parameters) |
| `noise_suppress` | bool | `false` | Also suppress stationary noise; needs echo cancellation |
| `raw_audio_topic` | string | `""` | Topic for the captured audio before echo cancellation, empty for none. Published only with echo cancellation, delayed to stay aligned with `audio_topic`, so the two can be compared |
| `reference_audio_topic` | string | `""` | Topic for the echo reference as given to the canceller (mono), empty for none. For checking the reference's timing: see [audio2_node.md](audio2_node.md#checking-echo-cancellation) |
| `log_frames` | bool | `false` | Log every audio chunk (debug output of the `audio2_stream.frames` logger), about 100 lines a second for each stream. For debugging; can be changed while the node runs. See [Logging](../../README.md#logging) |
| `chunk_qos_reliability` | string | `"reliable"` | Reliability of the audio chunk topics: `reliable` or `best_effort`. A `reliable` subscriber receives nothing from a `best_effort` publisher. See [Quality of service](../../README.md#quality-of-service). Read-only |
| `chunk_qos_depth` | integer | `100` | Chunks kept for a subscriber that has not yet received them, at least 1. Read-only |
| `audio_transport` | string | `"ros"` | How the node sends audio chunks: `ros`, `AudioChunk` messages on topics, or an installed [audio transport](../audio_transport.md) plugin, such as `memory` (within one process, between nodes in one component container). With another transport, the topic parameters name its endpoints. Read-only |
| `diagnostics_period` | double | `1.0` | How often to publish the node's status on `/diagnostics`, in seconds; 0 for never. See [Diagnostics](../../README.md#diagnostics). Read-only |

## Example Usage

```bash
# Run with default parameters (auto-start capture on default device)
ros2 run audio2_stream audio2_capture_node

# Run with custom device and mono audio
ros2 run audio2_stream audio2_capture_node --ros-args \
  -p device_name:="hw:1,0" \
  -p channels:=1

# Run with custom sample rate and topic
ros2 run audio2_stream audio2_capture_node --ros-args \
  -p samplerate:=44100 \
  -p audio_topic:="microphone_audio"

# Run without auto-start, then start and stop capture with its services
ros2 run audio2_stream audio2_capture_node --ros-args \
  -p auto_start:=false
ros2 service call /audio2_capture_node/start_capture std_srvs/srv/Trigger
ros2 service call /audio2_capture_node/stop_capture std_srvs/srv/Trigger
```

## Notes

- On Windows, WASAPI shared mode converts the device's audio to the requested sample rate and channel count. An unknown `device_name` logs the available device names
- Audio is captured as float. A device that cannot capture float is opened with 32-bit or 16-bit integer samples instead, which are converted to float. It is published as `chunk_encoding` says: 16-bit integers by default
- Audio chunks are published with a UUID that identifies the audio stream
- The node automatically cleans up finished audio streams
