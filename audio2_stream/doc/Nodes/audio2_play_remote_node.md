# audio2_play_remote_node

## Description

ROS2 node for streaming audio files to remote playback devices via ROS2 topics. This node reads local audio files and publishes them as audio chunks that can be played by other audio playback nodes. It enables distributed audio playback across multiple machines in a ROS2 network.

## Publishers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| (dynamic) | `audio2_stream_msgs/msg/AudioChunk` | Publishes audio file data as chunks (topic specified in PlayFile message) |

## Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `play_file_remote` | `audio2_stream_msgs/msg/PlayFile` | Receives requests to stream audio files remotely |

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `stream_queue_frames` | integer | `480` | Number of frames per audio chunk in the stream |
| `chunk_encoding` | string | `"s16le"` | How the audio of the published chunks is encoded (`stream.encoding`): `s16le` (raw 16-bit PCM), `f32le` (raw 32-bit float PCM), `wav` (a WAV file with float samples in each chunk) or `flac` (a 16-bit FLAC file in each chunk). See [Audio chunks](../../README.md#audio-chunks). Read-only |
| `frame_id` | string | `""` | The `header.frame_id` of the published chunks, such as the frame of the speaker they are played on. Empty for none. Read-only |
| `log_frames` | bool | `false` | Log every audio chunk (debug output of the `audio2_stream.frames` logger), about 100 lines a second for each stream. For debugging; can be changed while the node runs. See [Logging](../../README.md#logging) |
| `chunk_qos_reliability` | string | `"reliable"` | Reliability of the audio chunk topics: `reliable` or `best_effort`. A `reliable` subscriber receives nothing from a `best_effort` publisher. See [Quality of service](../../README.md#quality-of-service). Read-only |
| `chunk_qos_depth` | integer | `100` | Chunks kept for a subscriber that has not yet received them, at least 1. Read-only |
| `audio_transport` | string | `"ros"` | How the node sends audio chunks: `ros`, `AudioChunk` messages on topics, or an installed [audio transport](../audio_transport.md) plugin, such as `memory` (within one process, between nodes in one component container). With another transport, the topic parameters name its endpoints. Read-only |
| `diagnostics_period` | double | `1.0` | How often to publish the node's status on `/diagnostics`, in seconds; 0 for never. See [Diagnostics](../../README.md#diagnostics). Read-only |

## Example Usage

```bash
# Run with default parameters
ros2 run audio2_stream audio2_play_remote_node

# Run with custom queue size
ros2 run audio2_stream audio2_play_remote_node --ros-args \
  -p stream_queue_frames:=1024

# Request remote playback of a file
ros2 topic pub --once /play_file_remote audio2_stream_msgs/msg/PlayFile \
  "{path: '/path/to/audio.wav', topic: 'remote_audio_stream'}"

# Stream a file in a loop, then stop it
ros2 topic pub --once /play_file_remote audio2_stream_msgs/msg/PlayFile \
  "{path: '/path/to/audio.wav', topic: 'remote_audio_stream', play_type: 1}"
ros2 topic pub --once /play_file_remote audio2_stream_msgs/msg/PlayFile \
  "{path: '/path/to/audio.wav', topic: 'remote_audio_stream', play_type: 2}"
```

## Notes

- The topic name for publishing audio chunks is specified in the `PlayFile` message
- The `PlayFile` message's `handle` is sent in the header of every chunk, so the receiving `audio2_play_node` applies it (see its Stream Handling section)
- Multiple files can be streamed concurrently on different topics
- `play_type` is `0` (`PLAY_ONCE`, the default) to stream the file once, `1` (`PLAY_LOOP`) to stream it in a loop, or `2` (`PLAY_STOP`) to stop the streams of the file at `path` to `topic`. Stopping publishes the stream's end-of-stream chunk, so the receiving node ends it after the audio it has already received
- The node automatically handles audio file format conversions
- Finished streams are cleaned up automatically every 20ms
- This node is typically used in conjunction with `audio2_play_node` on remote machines
