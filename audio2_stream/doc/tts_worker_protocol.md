# Text-to-speech worker protocol

A text-to-speech worker is a program that `audio2_play_node` starts once and keeps running, sending it one request at a time over its stdin and reading audio from its stdout. Workers suit engines written in Python (or anything else that should not run inside the node): the model loads once, a crash in the worker cannot take down playback, and its dependencies stay out of the node's process.

This is version 1 of the protocol.

## Registering a worker

A package registers a worker in the ament resource index, under resource type `audio2_stream_tts_workers`. The resource name is the provider name that selects it (`TtsRequest.provider.name`); it may contain only letters, digits, `-` and `_`. The resource file's content is a JSON object:

```json
{"executable": "lib/my_package/my_worker", "args": ["--some-option"]}
```

- `executable` (required): the program to run. A relative path is relative to the install prefix the resource was found in. An absolute path is used as is.
- `args` (optional): arguments passed to it.

For an `ament_python` package, install the file with `data_files` in `setup.py`:

```python
('share/ament_index/resource_index/audio2_stream_tts_workers', ['resource/my-provider']),
```

where `resource/my-provider` contains `{"executable": "lib/my_package/my_worker"}` and `my_worker` is a `console_scripts` entry point.

A built-in provider (`espeak`, `piper`) or an engine plugin with the same name takes precedence over a worker; a worker takes precedence over an HTTP template.

## Lifetime

- The worker is started the first time its provider is used, or at startup if it is listed in the node's `tts_preload` parameter.
- On starting, it must send a hello frame within the node's `tts_worker_start_timeout` (seconds, default 60), after loading its models.
- Its stderr is the node's stderr; use it for logging. Nothing but frames may be written to stdout.
- The node sends one request at a time, and sends the next only after the end frame of the previous one.
- If the worker exits, the request in progress fails and the worker is started again for the next request.
- To stop the worker, the node sends `shutdown` and closes its stdin. The worker should exit when either arrives. If it has not exited within 2 seconds it is terminated.
- The worker should ignore SIGINT: when the node is stopped with Ctrl-C, the signal also reaches the worker, and the node will close its stdin.

## Requests (node to worker, stdin)

One JSON object per line (UTF-8, terminated by `\n`):

| Request | Meaning |
|---|---|
| `{"op": "synthesize", "id": 7, "text": "...", "voice": "...", "model": "...", "format": "..."}` | Synthesize `text`. `voice`, `model` and `format` come from `TtsRequest.provider` and may be empty. `id` identifies the request's reply frames. |
| `{"op": "cancel", "id": 7}` | Stop request `id` as soon as possible and send its end frame. Ignore it if that request has already ended. |
| `{"op": "shutdown"}` | Exit. |

Unknown requests should be ignored, so later versions can add requests.

## Replies (worker to node, stdout)

Binary frames: a 1-byte type, a 4-byte little-endian payload length, then the payload. A payload is at most 16 MiB.

| Type | Payload | When |
|---|---|---|
| `H` hello | JSON: `{"protocol": 1, "voices": ["..."]}`. `voices` is optional. If the worker cannot start (for example, its model is missing), it sends `{"protocol": 1, "error": "..."}` and exits. | Once, at startup |
| `F` format | JSON: `{"id": 7, "samplerate": 22050, "channels": 1, "sample_format": "s16"}` | Once per request, before its audio |
| `A` audio | The request id (4-byte little-endian unsigned), then interleaved little-endian samples: a whole number of frames | Any number of times, after the format |
| `E` end | JSON: `{"id": 7, "error": null}`, or an error message in place of `null` | Once per request, last |

- `samplerate` must be one the node supports: 8000, 16000, 22050, 24000, 32000, 44100, 48000, 96000 or 192000.
- `channels` is 1 or 2.
- `sample_format` is `s16` (16-bit signed), `s32` (32-bit signed) or `f32` (32-bit float, -1.0 to 1.0).
- Send audio as it is produced, in pieces of any size: the node plays it as it arrives. Splitting the text into sentences and sending each as it is synthesized gives most of the latency benefit of a streaming engine.
- After a cancel, frames for that request still in flight are discarded by the node, so the worker does not need to check for a cancel between every write.

## Python helper

`audio2_stream` installs the Python module `audio2_stream_tts_worker`, which implements this protocol. A worker supplies a function that creates its engine; the engine's `synthesize` returns the audio format and an iterable of audio pieces (`bytes`, or NumPy arrays converted to the format):

```python
from audio2_stream_tts_worker import AudioFormat, serve


class MyEngine:
    def __init__(self):
        import my_tts            # Import heavy modules here, after serve() has protected stdout
        self.model = my_tts.load()

    def voices(self):
        return ['default']

    def synthesize(self, request):
        def pieces():
            for sentence in split_sentences(request.text):
                yield self.model.speak(sentence)      # float32 NumPy array
        return AudioFormat(samplerate=22050, channels=1, sample_format='s16'), pieces()


def main():
    serve(MyEngine)
```

`serve()` moves file descriptor 1 aside before creating the engine, so anything else written to stdout (including by C libraries) goes to stderr instead of corrupting the frames. It handles cancellation between pieces, reports exceptions from `synthesize` in the end frame, and ignores SIGINT.
