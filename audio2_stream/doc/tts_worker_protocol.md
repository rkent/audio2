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

An engine plugin with the same name takes precedence over a worker; a worker takes precedence over an HTTP template.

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

## Shared engine code (`audio2_stream_tts`)

The text-to-speech packages of this repository (`audio2_espeak_tts`, `audio2_piper_tts`, `audio2_kitten_tts`, `audio2_tiny_tts` and `audio2_voca_tts`) each offer one engine two ways, as a worker and as an HTTP server, and share the code for both through the Python package `audio2_stream_tts`, which `audio2_stream` also installs. An engine provides `voices()` and `stream(text, voice='', speed=None)`, which returns the audio format and the audio pieces, produced as they are synthesized (`audio2_stream_tts.engine.TtsEngine`). Then:

| Module | Provides |
|---|---|
| `audio2_stream_tts.worker` | `run_worker(program, parser, make_engine)`: the whole `main()` of a worker program (options, logging to stderr, and `serve()`) |
| `audio2_stream_tts.server` | `create_app(engine, name)`: a Flask app with `POST /` (`text` or `input`, `voice`, `speed`; returns WAV; JSON errors with status 400 or 500), `GET /voices` and `GET /health`, to which a package can add its own routes and request fields; and `run_server(node_name, default_port, setup)`: the node, with its `host`, `port` and `debug` parameters, serving the app with waitress |
| `audio2_stream_tts.audio` | Converting pieces, `silence()` in whole frames, `join_sentences()` (pauses between sentences), and `to_wav()` |
| `audio2_stream_tts.text` | `split_sentences()` |
| `audio2_stream_tts.testing` | `run_worker(command, requests)`, which runs a worker through this protocol and returns its frames and log, and `read_wav()` |

```python
import argparse

from audio2_stream_tts.worker import run_worker


def make_engine(options):
    from my_package.engine import MyEngine   # Heavy imports here, once stdout is protected
    return MyEngine(voice=options.voice)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--voice', default='')
    run_worker('my_tts_worker', parser, make_engine, argv)
```

Flask, waitress and rclpy are imported only by the server functions, so packages that use them declare them; `audio2_stream` does not depend on them.
