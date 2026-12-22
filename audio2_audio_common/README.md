# audio2_audio_common

Bridges between audio2's `AudioChunk` streams and the raw audio of
[audio_common](https://github.com/ros-drivers/audio_common) (`audio_common_msgs/AudioData`,
`AudioDataStamped` and `AudioInfo`), so audio2 nodes and audio_common nodes can be used
together:

- `audio_common_to_audio2` publishes audio_common audio, such as from `audio_capture`, as an
  audio2 stream, for audio2's play, record and speech-to-text nodes.
- `audio2_to_audio_common` publishes an audio2 stream, such as from `audio2_capture_node`, as
  audio_common audio, for `audio_play` or other nodes that take `AudioData`.

Both are also composable components: `audio2_audio_common::AudioCommonToAudio2` and
`audio2_audio_common::Audio2ToAudioCommon`.

The package also installs the [audio transport](../audio2_stream/doc/audio_transport.md)
`audio_common`, by which audio2's play, record and speech-to-text nodes take audio_common audio
directly, without `audio_common_to_audio2`: see [The audio_common transport](#the-audio_common-transport).

This is for the audio_common released in ROS 2 distributions (package `audio_common_msgs`,
from ros-drivers). The fork that whisper_ros uses has other messages of the same package name,
and is not supported.

## Formats

audio_common audio has one format, which `AudioInfo` describes. The bridges take raw samples
only: `S16LE` (16-bit integers, as `audio_capture` sends by default) or `F32LE` (32-bit floats).
`audio_capture` sends MP3 unless its `format` parameter is `wave`; set it to `wave`:

```bash
ros2 run audio_capture audio_capture_node --ros-args -p format:=wave
```

audio2 streams can have any format, and several can play at once. `audio2_to_audio_common`
converts each stream to its one format (resampling, and mixing channels), and publishes one
stream at a time: chunks of other streams are dropped, with a warning, until the stream it
follows ends.

## audio_common_to_audio2

Each run of audio, until no audio arrives for `idle_timeout` seconds, is published as an audio2
stream: chunks of raw audio, as audio_common sends it, then the end of the stream.

| Topic | Type | |
|---|---|---|
| `audio` (`audio_topic`) | `audio_common_msgs/AudioData`, or `AudioDataStamped` with `stamped` | Subscribed: the audio |
| `audio_info` (`info_topic`) | `audio_common_msgs/AudioInfo` | Subscribed: its format |
| `capture_audio_chunks` (`chunk_topic`) | `audio2_stream_msgs/AudioChunk` | Published: the stream |

| Parameter | Type | Default | Description |
|---|---|---|---|
| `audio_topic` | string | `"audio"` | Topic of the audio |
| `stamped` | bool | `false` | Take `AudioDataStamped` (such as `audio_stamped`), whose header stamps the chunks |
| `info_topic` | string | `"audio_info"` | Topic of `AudioInfo`; empty to take the format from the parameters only |
| `sample_rate`, `channels`, `sample_format` | int, int, string | `16000`, `1`, `"S16LE"` | The audio's format, until `AudioInfo` gives it |
| `chunk_topic` | string | `"capture_audio_chunks"` | Topic of the chunks published, where `audio2_stt_node` listens by default |
| `description` | string | `""` | The stream's description; empty for `audio_common` and the audio topic |
| `handle` | int | `0` (mix) | The stream's `handle`: how a play node mixes it with others |
| `frame_id` | string | `""` | `header.frame_id` of the chunks; with `stamped`, the audio's own, unless that is empty |
| `idle_timeout` | double | `1.0` | Seconds without audio that end the stream |
| `chunk_qos_reliability`, `chunk_qos_depth` | | | QoS of the chunks; see [audio2_stream](../audio2_stream/README.md#quality-of-service) |

All are read-only. Without `stamped`, chunks are stamped when they are published.

## audio2_to_audio_common

| Topic | Type | |
|---|---|---|
| `capture_audio_chunks` (`chunk_topic`) | `audio2_stream_msgs/AudioChunk` | Subscribed: the streams |
| `audio` (`audio_topic`) | `audio_common_msgs/AudioData` | Published: the audio |
| `audio_stamped` (`stamped_topic`) | `audio_common_msgs/AudioDataStamped` | Published: the audio, with the header of its chunk |
| `audio_info` (`info_topic`) | `audio_common_msgs/AudioInfo` | Published once, kept for later subscribers (transient local): the format |

| Parameter | Type | Default | Description |
|---|---|---|---|
| `chunk_topic` | string | `"capture_audio_chunks"` | Topic of the streams |
| `audio_topic`, `stamped_topic`, `info_topic` | string | `"audio"`, `"audio_stamped"`, `"audio_info"` | Topics published; empty for none |
| `sample_rate`, `channels`, `sample_format` | int, int, string | `16000`, `1`, `"S16LE"` | Format of the audio published: `S16LE` or `F32LE` |
| `idle_timeout` | double | `1.0` | A stream that sends nothing for this many seconds has ended, if its end-of-stream chunk was lost |
| `chunk_qos_reliability`, `chunk_qos_depth` | | | QoS of the chunks; see [audio2_stream](../audio2_stream/README.md#quality-of-service) |

All are read-only.

## The audio_common transport

A node whose `audio_transport` parameter is `audio_common` receives audio_common audio as
`audio_common_to_audio2` would publish it: each run of audio, until none arrives for
`audio_common.idle_timeout` seconds, is a stream. Its topic parameters, such as the speech-to-text
node's `audio_topic` or the record node's `audio_topics`, name the topics of the audio
(`AudioData`, or `AudioDataStamped` with `audio_common.stamped`).

It only receives: a capture or play-remote node cannot send with it. To send audio2 audio to
audio_common, use the `ros` transport and `audio2_to_audio_common`.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `audio_common.stamped` | bool | `false` | Take `AudioDataStamped`, whose header stamps the chunks |
| `audio_common.info_topic` | string | `"audio_info"` | Topic of `AudioInfo`; empty to take the format from the parameters only |
| `audio_common.sample_rate`, `audio_common.channels`, `audio_common.sample_format` | int, int, string | `16000`, `1`, `"S16LE"` | The audio's format, until `AudioInfo` gives it |
| `audio_common.description` | string | `""` | The streams' description; empty for `audio_common` and the audio's topic |
| `audio_common.handle` | int | `0` (mix) | The streams' `handle`: how a play node mixes them with others |
| `audio_common.frame_id` | string | `""` | `frame_id` of the chunks; with `stamped`, the audio's own, unless that is empty |
| `audio_common.idle_timeout` | double | `1.0` | Seconds without audio that end a stream |

All are read-only, and are the same for each topic a node listens to.

What audio_common audio lacks, the transport makes up, so some of what audio2's own streams do is
lost:

- A lost message cannot be detected, so it is not filled with silence: the audio after it comes
  early.
- The audio of several publishers on one topic is taken as one stream, interleaved.
- A stream ends only by `idle_timeout`, so the speech-to-text node finishes an utterance, and the
  record node a file, that much later.

```bash
# audio_common's microphone, transcribed by audio2 without the bridge
ros2 run audio_capture audio_capture_node --ros-args -p format:=wave
ros2 run audio2_stream audio2_stt_node --ros-args -p audio_transport:=audio_common \
  -p audio_topic:=audio
```

## Examples

```bash
# audio_common's microphone, transcribed by audio2
ros2 run audio_capture audio_capture_node --ros-args -p format:=wave
ros2 run audio2_audio_common audio_common_to_audio2
ros2 run audio2_stream audio2_stt_node

# audio2's microphone, played by audio_common's audio_play (which takes 16 kHz mono S16LE
# with format wave)
ros2 run audio2_stream audio2_capture_node
ros2 run audio2_audio_common audio2_to_audio_common
ros2 run audio_play audio_play_node --ros-args -p format:=wave
```

audio_common's launch files (such as `capture_wave.launch.py`) run its nodes in the namespace
`audio`, so their topics are `/audio/audio` and `/audio/audio_info`: set the bridge's topics to
match, such as `-p audio_topic:=/audio/audio -p info_topic:=/audio/audio_info`.
