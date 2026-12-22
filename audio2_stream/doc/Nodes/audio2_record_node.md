# audio2_record_node

## Description

Records audio streamed as `AudioChunk` messages, such as the microphone from [`audio2_capture_node`](audio2_capture_node.md) or [`audio2_node`](audio2_node.md), to sound files. Each stream (each UUID) on a topic gets its own file.

It records the topics in `audio_topics` from startup (`auto_record`), or the topics that `RecordFile` commands name, or both.

A file is closed when:

- its stream ends (its end-of-stream chunk arrives);
- the stream has been recorded for `max_seconds`: the rest of it is not recorded;
- no chunk has arrived for 2 seconds;
- recording of the topic stops;
- the node stops.

A capture stream runs until the capture node stops, so it is recorded until then.

A file has the stream's sample rate and channel count. If they change partway through, the stream continues in a new file. Chunks lost in transit (missing sequence numbers) are recorded as silence, so the timing stays right.

## Subscriptions

| Topic | Message Type | Description |
|-------|--------------|-------------|
| Each recorded topic | `audio2_stream_msgs/msg/AudioChunk` | Audio to record |
| `record_file` | `audio2_stream_msgs/msg/RecordFile` | Commands to start and stop recording a topic |

## Services

| Service | Service Type | Description |
|---------|--------------|-------------|
| `~/shutdown` | `std_srvs/srv/Empty` | Stops the node, with the same cleanup as Ctrl-C |

A launch file that ends on its own can call `~/shutdown` before its `Shutdown` action: launch stops nodes with SIGINT, which Windows does not support, so there it kills them instead, skipping their cleanup (see `echo_test.launch.py` in the audio2 package).

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `audio_topics` | string array | `["capture_audio_chunks"]` | Topics recorded from startup if `auto_record` is true. The first is also the topic of a `RecordFile` command that names none |
| `auto_record` | bool | `true` | Record `audio_topics` from startup. If false, nothing is recorded until a `RECORD_START` command |
| `file_pattern` | string | `"audio2_recordings/{time}_{description}.wav"` | File name pattern (see below). Relative to the node's working directory |
| `max_seconds` | double | `0.0` | Most audio recorded from each stream, in seconds, over all its files. The rest of a longer stream is not recorded. 0 for no limit |
| `split_seconds` | double | `0.0` | Longest file, in seconds; a longer stream continues in a new file. 0 for no limit |
| `log_frames` | bool | `false` | Log every audio chunk (see [Logging](../../README.md#logging)) |
| `chunk_qos_reliability` | string | `"reliable"` | Reliability of the audio chunk topics: `reliable` or `best_effort`. A `reliable` subscriber receives nothing from a `best_effort` publisher. See [Quality of service](../../README.md#quality-of-service). Read-only |
| `chunk_qos_depth` | integer | `100` | Chunks kept for a subscriber that has not yet received them, at least 1. Read-only |
| `audio_transport` | string | `"ros"` | How the node receives audio chunks: `ros`, `AudioChunk` messages on topics, or an installed [audio transport](../audio_transport.md) plugin, such as `memory` (within one process, between nodes in one component container). With another transport, the topic parameters name its endpoints. Read-only |
| `diagnostics_period` | double | `1.0` | How often to publish the node's status on `/diagnostics`, in seconds; 0 for never. See [Diagnostics](../../README.md#diagnostics). Read-only |

## File names

The pattern's placeholders:

| Placeholder | Value |
|---|---|
| `{time}` | Local time the stream started, `YYYYmmdd-HHMMSS` |
| `{description}` | The stream's description (`StreamHeader.description`), with characters other than letters, digits and `-` replaced by `_`, at most 60 characters |
| `{uuid}` | First 8 hex digits of the stream's UUID |
| `{n}` | File number: 1, then 2, 3... for files split by `split_seconds` or a format change |

Existing files are never overwritten: the next free number is used. Without `{n}` in the pattern, numbers after 1 go before the extension (`mic_2.wav`). Directories are created as needed, and a leading `~/` is the home directory.

The extension chooses the format:

| Extension | Format |
|---|---|
| `.wav` | WAV, 32-bit float samples. The header is kept up to date as audio is written, so the file can be read even if the node is killed |
| `.flac` | FLAC, 16-bit |
| `.ogg` | Ogg Vorbis |
| `.opus` | Ogg Opus, the smallest for speech. Only at 8, 12, 16, 24 or 48 kHz |
| `.mp3` | MP3 |

## Commands

A `RecordFile` message on `record_file`:

| Field | Meaning |
|---|---|
| `command` | `RECORD_START` (0) or `RECORD_STOP` (1) |
| `topic` | Topic to record or stop; empty for the first of `audio_topics` |
| `path` | File name pattern for `RECORD_START`; empty for `file_pattern` |
| `max_seconds` | Most audio recorded from each stream, for `RECORD_START`; 0 for the `max_seconds` parameter |
| `split_seconds` | Longest file for `RECORD_START`; 0 for the `split_seconds` parameter |

Starting a topic already being recorded, or stopping one that is not, logs a warning. Commands work whatever `auto_record` is, so they can also stop a topic recorded from startup.

## Example Usage

```bash
# Record the microphone (audio2_capture_node or audio2_node) until Ctrl-C
ros2 run audio2_stream audio2_record_node

# Record the microphone to FLAC files in ~/recordings, at most 10 minutes each
ros2 launch audio2_stream record.launch.py \
  file_pattern:='~/recordings/{time}_{n}.flac' split_seconds:=600

# Record one minute of the microphone
ros2 run audio2_stream audio2_record_node --ros-args -p max_seconds:=60

# Wait for commands, then record one take
ros2 run audio2_stream audio2_record_node --ros-args -p auto_record:=false
ros2 topic pub --once /record_file audio2_stream_msgs/msg/RecordFile \
  "{topic: capture_audio_chunks, path: take1.wav, command: 0}"
ros2 topic pub --once /record_file audio2_stream_msgs/msg/RecordFile \
  "{topic: capture_audio_chunks, command: 1}"
```

To record the microphone with and without echo cancellation from one take, see [audio2_node.md](audio2_node.md#recording).
