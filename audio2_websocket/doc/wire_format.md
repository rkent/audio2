# The websocket transport's messages

Each chunk of a stream is one binary WebSocket message: a header of 48 bytes, then the stream's
description, the chunk's frame id, and its samples. Numbers are little-endian. This is version 1.

| Offset | Size | Field | |
|---|---|---|---|
| 0 | 4 | magic | The bytes `A2CH` |
| 4 | 1 | version | 1 |
| 5 | 1 | flags | Bit 0: this message ends the stream, and has no samples |
| 6 | 1 | handle | How a play node mixes the stream with others: `StreamHeader.handle` of [audio2_stream_msgs](../../audio2_stream_msgs/msg/StreamHeader.msg) (0 to mix) |
| 7 | 1 | encoding | Of the samples: 1 = 16-bit signed integers (full scale 32767), 2 = 32-bit floats (full scale 1.0); 0 in an end message |
| 8 | 16 | stream id | A UUID, the same in every message of a stream, and different for each stream (RFC 9562; random, version 4, for a new one) |
| 24 | 4 | sequence | The chunk's place in its stream: 1, 2, 3...; 0 in an end message |
| 28 | 4 | sample rate | Frames a second, 1 to 768000; 0 in an end message |
| 32 | 2 | channels | 1 to 64; 0 in an end message |
| 34 | 2 | description length | Bytes of the description |
| 36 | 2 | frame id length | Bytes of the frame id |
| 38 | 2 | reserved | 0 |
| 40 | 8 | stamp | When the chunk's audio was captured, in nanoseconds (signed) of the sender's ROS time: since 1970, unless it uses simulated time; 0 if not known, which a receiver takes as when it received the chunk |
| 48 | | description | UTF-8 text naming the stream, such as `browser microphone` |
| | | frame id | UTF-8: the frame of the audio's source, such as `mic_link`; may be empty |
| | | samples | Interleaved samples (left, right, left...), whole frames only |

A stream is its audio messages, numbered from 1, then an end message. A receiver may get a stream
without its end, if the sender is cut off: audio2's nodes end such a stream when no audio comes
for a while. A chunk usually holds 10 to 100 ms of audio; audio2's nodes send 480 frames (10 ms
at 48 kHz) unless their `stream_queue_frames` parameter says otherwise.

A message that does not start with `A2CH`, or is of another version, or whose lengths or samples
do not fit, is dropped.
