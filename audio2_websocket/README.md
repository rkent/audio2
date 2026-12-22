# audio2_websocket

The [audio transport](../audio2_stream/doc/audio_transport.md) `websocket`: audio2's streams of
audio chunks over WebSocket connections, one binary message a chunk. Programs that do not run
ROS, such as a browser page or a small device, can send audio to audio2's speech-to-text, play
and record nodes, or receive it from its capture and play-remote nodes.

A node uses it when its `audio_transport` parameter is `websocket`. Its topic parameters, such as
the speech-to-text node's `audio_topic` or the record node's `audio_topics`, then name endpoints:

| Endpoint | |
|---|---|
| `ws://HOST:PORT/PATH` | Connect to the WebSocket server at that URL. `PORT` is 80 if not given |
| `serve://HOST:PORT/PATH` | Serve WebSocket connections to `PATH` on `PORT`, at the address `HOST`: `127.0.0.1` (this computer only) if empty, as in `serve://:8765/speech`; `0.0.0.0` for any |

`PATH` is `/` if not given. Either kind of endpoint can send or receive:

- A node that receives from a served path takes the chunks of every client connected to it.
- A node that sends to a served path sends its chunks to every client connected to it.
- A node that receives from a `ws://` URL takes the chunks the server sends on that connection.
- A node that sends to a `ws://` URL sends its chunks to the server.

A browser can only connect, so a node it talks to serves: for instance, a speech-to-text node
that receives from `serve://0.0.0.0:8765/speech`, to which a page sends its microphone's audio.

```bash
# Transcribe what WebSocket clients send to port 8765, path /speech
ros2 run audio2_stream audio2_stt_node --ros-args -p audio_transport:=websocket \
  -p audio_topic:=serve://0.0.0.0:8765/speech

# Send this computer's microphone to that node, on robot.local
ros2 run audio2_stream audio2_capture_node --ros-args -p audio_transport:=websocket \
  -p audio_topic:=ws://robot.local:8765/speech
```

Servers and connections, once opened, stay open as long as the node, so that clients stay
connected between streams. A connection that is lost is made again, every 0.1 to 2 seconds. All
the nodes of a process (in one component container) share a server of one address and port.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `websocket.encoding` | string | `"s16le"` | How the samples of the chunks a node sends are encoded: `s16le` (16-bit integers) or `f32le` (32-bit floats). Either is received |
| `websocket.token` | string | `""` | If not empty, a served path takes only clients whose URL has the query `token=` and this value, such as `ws://robot.local:8765/speech?token=...`; the node's own connections add it to their URLs |

Both are read-only. A server shared by the nodes of a process takes the token of the first.

## What is lost, and when

A WebSocket delivers messages whole and in order, so chunks are lost only when a connection is
down or a peer is too slow:

- A connection that is not yet up, or is being made again, holds what is written to it, up to
  512 KiB and 2 seconds of it, the newest kept, and sends it once it is up. A node's first stream
  starts as its connection is made, so it is not cut short.
- A connection drops chunks while more than 1 MiB waits to be sent; a server, while more than
  4 MiB waits for its clients. A client that takes nothing for 2 seconds is disconnected.
- A server sends only to the clients connected to it then: a client that connects in the middle
  of a stream gets the rest of it.

The speech-to-text and record nodes fill lost chunks with silence, by their sequence numbers,
to keep the stream's timing (see
[audio_transport.md](../audio2_stream/doc/audio_transport.md#chunks)); the play node plays what
arrives.

## Security

The transport speaks `ws://`, not `wss://`: the audio is not encrypted, and anyone who can reach
a served port can send audio to it and hear what is sent from it. A server listens on
`127.0.0.1` unless told otherwise; to serve other computers, set `websocket.token` too, and serve
only networks you trust. A page that sends a browser's microphone must itself be served over
HTTPS or from `localhost`, which browsers require for microphone access; for another computer,
put the node's port behind an HTTPS proxy that forwards WebSocket connections.

A client connecting to a path that is not served, or without the token, is disconnected with
close code 1008 (policy violation).

## The messages

Each chunk is one binary WebSocket message: see [doc/wire_format.md](doc/wire_format.md), for
writing a client in another language. Text messages are ignored.

## Building

IXWebSocket comes from [ixwebsocket_vendor](../ixwebsocket_vendor/README.md), which builds a
pinned release without TLS or zlib, linked into the plugin.
