# Audio transports

An audio transport carries streams of audio chunks between nodes, or between a node and something else: a browser, a network peer, another process. It is a pluginlib plugin derived from `audio2_stream::AudioTransport` ([`AudioTransport.hpp`](../include/audio2_stream/AudioTransport.hpp)). This page is for writing one.

The nodes that send or receive audio chunks (capture, play, play-remote, speech-to-text and record) use the transport their `audio_transport` parameter names, `ros` by default. Their topic parameters, such as `audio_topic`, name the transport's endpoints. These transports exist:

- `ros` ([`src/lib/RosTransport.cpp`](../src/lib/RosTransport.cpp)), built in: `AudioChunk` messages on topics, encoded as the node's `chunk_encoding` parameter says, with the QoS of its `chunk_qos_*` parameters. A plugin cannot replace it.
- `memory` ([`src/plugins/MemoryTransport.cpp`](../src/plugins/MemoryTransport.cpp)), a plugin: streams within one process, between writers and listeners of the same endpoint name, such as nodes in one component container, without serializing the audio. It is also a short, complete example.
- `audio_common` ([`audio2_audio_common`](../../audio2_audio_common/README.md#the-audio_common-transport)), a plugin in another package: receives audio_common's `AudioData` as streams, without a bridge node. It only receives.
- `websocket` ([`audio2_websocket`](../../audio2_websocket/README.md)), a plugin in another package: streams over WebSocket connections, to and from browsers and other programs that need not run ROS. Its endpoints connect (`ws://HOST:PORT/PATH`) or serve (`serve://HOST:PORT/PATH`).

All the nodes of a stream must use the same transport: a capture node on `memory` and a speech-to-text node on `ros` do not hear each other.

## Chunks

A transport carries `ChunkEvent`s ([`ChunkEvent.hpp`](../include/audio2_stream/ChunkEvent.hpp)), not messages: a stream's id (a UUID), the chunk's sequence number (from 1), whether it ends the stream, the stream's handle and description, a stamp and frame, and the audio as interleaved float samples with their sample rate and channel count. How a chunk is encoded on the way, and whether it is compressed, is up to the transport.

A transport may lose, repeat or reorder chunks. Consumers that keep a stream's timing, speech-to-text and recording, use `ChunkSequence` to drop late and repeated chunks and to fill lost ones with silence; playback plays what arrives.

## The interface

```cpp
class AudioTransport
{
public:
  virtual std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) = 0;
  virtual std::optional<std::string> open_writer(
    const std::string & endpoint, std::unique_ptr<ChunkWriter> & writer) = 0;
  virtual std::optional<std::string> listen(
    const std::string & endpoint, ChunkCallback on_chunk,
    std::unique_ptr<ChunkListener> & listener) = 0;
};
```

- `initialize()` is called once, on first use, from the node's thread. A transport's parameters start with its name (`name.parameter`). A failure is retried on next use.
- An *endpoint* means what the transport says: a topic, a URL, a port, a name.
- `ChunkWriter::write()` sends one chunk. Calls come from one thread at a time (a stream's sink thread), at the pace of the audio, so it should not wait for the receiver. One writer may carry several streams, told apart by their id. An error ends the stream.
- `listen()` calls `on_chunk` with each chunk sent to the endpoint, until the listener is destroyed. Calls for one listener never overlap and keep the order the transport received the chunks in, but may come from any thread. A listener must not be destroyed from its own callback.
- Writers and listeners must not outlive their transport: their code is in the plugin's library. Keep the transport's `shared_ptr` while they are in use.
- `calls_from_executor()` returns true for a transport that calls every listener from the node's executor, in its default callback group, as a subscription does (`ros`). The nodes then handle chunks directly. For any other transport, `ChunkInput` queues the chunks and hands them to the node from a timer every 5 ms (`ChunkInput::POLL_PERIOD`), so the nodes need no locking of their own.

Every error is returned as a message, never thrown.

## Receiving chunks

A node receives chunks with `ChunkInput` ([`ChunkInput.hpp`](../include/audio2_stream/ChunkInput.hpp)), which calls it from its executor whatever the transport:

```cpp
std::unique_ptr<audio2_stream::ChunkInput> input;
if (auto err = audio2_stream::ChunkInput::open(node, transport, "speech",
    [this](audio2_stream::ChunkEvent chunk) {/* ... */}, input)) { /* ... */ }
```

## Sending a stream

`ChunkSink` ([`ChunkSink.hpp`](../include/audio2_stream/ChunkSink.hpp)) is the sink of an `AudioStream` that sends its audio through a writer, as `MessageSink` publishes it as messages: a chunk of `queue_frames()` frames each period, numbered from 1, with the stream's UUID, then the end of the stream, however it ended.

```cpp
audio2_stream::AudioTransportRegistry transports(node);
std::string error;
auto transport = transports.get("memory", error);  // nullptr, with error, on failure
// The registry may go now: the transport keeps its plugin loaded
std::unique_ptr<audio2_stream::ChunkWriter> writer;
if (auto err = transport->open_writer("speech", writer)) { /* ... */ }
auto sink = std::make_unique<audio2_stream::ChunkSink>(transport, std::move(writer),
  audio2_stream::ChunkSink::Options{.description = "microphone"});
```

## Writing one

Export the class for package `audio2_stream`, with base class `audio2_stream::AudioTransport`; its name is the transport's name (letters, digits, `-` and `_`):

```xml
<library path="my_transport">
  <class name="mine" type="my_package::MyTransport" base_class_type="audio2_stream::AudioTransport">
    <description>What it carries, and to where</description>
  </class>
</library>
```

```cmake
find_package(audio2_stream REQUIRED)
find_package(pluginlib REQUIRED)
add_library(my_transport SHARED src/my_transport.cpp)
target_link_libraries(my_transport PRIVATE audio2_stream::audio_transport pluginlib::pluginlib)
pluginlib_export_plugin_description_file(audio2_stream plugins.xml)
install(TARGETS my_transport LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
```

`audio2_stream::audio_transport` gives the headers only. A transport that uses `ChunkSequence` or the chunk codec links `audio2_stream::audio2_stream` too.
