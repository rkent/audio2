# audio2_piper_tts

[Piper](https://github.com/OHF-Voice/piper1-gpl) text-to-speech for `audio2_play_node`, in two
forms that share one engine (`engine.py`):

- **Worker** (`piper_tts_worker`, provider `piper`): a text-to-speech
  [worker](../audio2_stream/doc/tts_worker_protocol.md) that `audio2_play_node` starts and keeps
  running itself. To use it for a `TtsRequest` that names no provider, set the node's
  `tts_default_provider` parameter to `piper` (the default is `flite`). Speech plays a
  sentence at a time, as it is synthesized. No server needs to be started.
- **HTTP server** (`piper_tts_server`): a ROS node serving Piper's HTTP API, which
  `audio2_play_node` reaches through its `piper-http` template, and other programs can use too.

Piper's neural voices sound natural and run comfortably on a CPU. Each voice is loaded the first
time it is used and then stays loaded, so only the first request for a voice waits for it.

This package is GPL-3.0-or-later, because it uses Piper (piper1-gpl), which is GPL-3.0.

## Installing

Piper is installed with pip (`pip_requirements.txt`):

```bash
pip install piper-tts
```

Build the package along with `audio2_stream`:

```bash
colcon build --packages-up-to audio2_stream audio2_piper_tts
source install/setup.bash
```

## Voices

A voice is a pair of files, `VOICE.onnx` and `VOICE.onnx.json`. Download one with Piper's tool,
for example:

```bash
python3 -m piper.download_voices --download-dir .cache/piper_tts en_US-joe-medium
```

The [list of voices](https://huggingface.co/rhasspy/piper-voices) has samples of each, in
many languages. A voice's name is its path there: `de_DE/thorsten/medium` is
`de_DE-thorsten-medium`. Each voice's `.onnx.json` names the espeak-ng language its text is
read in, so a German voice reads German.

The worker and the server both look for voices in the folder `.cache/piper_tts`, in their
working directory, and both use `en_US-joe-medium` when a request names no voice.

The worker downloads a voice that is not installed into that folder the first time a request
names it (it is installed with `--download`, in `resource/piper`), so only that request waits
for it. So does the server, unless its `auto_download_voices` parameter is false.

## Worker: provider `piper`

With `audio2_play_node` running:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello there. How are you today?', provider: {name: 'piper', voice: 'en_US-joe-medium'}}"
```

`provider.voice` names the voice; when it is empty, the worker's `--voice` is used. The node
starts the worker on the first `piper` request (or at startup, with
`-p tts_preload:="['piper']"`), and it then stays running. The default voice is loaded when the
worker starts, if it is installed.

The worker's options are fixed when it is installed, in `resource/piper` (`"args"`; see the
worker protocol). Run `ros2 run audio2_piper_tts piper_tts_worker --help` to list them:

| Option | Meaning |
|---|---|
| `--data-dir` | Folder of voices; may be given more than once (default: `.cache/piper_tts`, in the working directory) |
| `--voice` | Voice for requests that do not name one (default: `en_US-joe-medium`) |
| `--download` | Download voices that are not installed, into the download folder |
| `--download-dir` | Folder that voices are downloaded into, also searched for voices (default: the first data folder) |
| `--cuda` | Run the voices with CUDA |

## HTTP server

```bash
ros2 run audio2_piper_tts piper_tts_server
```

It listens on port 5000, which the `piper-http` template in `audio2_stream` expects:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello from the server.', provider: {name: 'piper-http', voice: 'en_US-joe-medium'}}"
```

The server's ROS parameters and HTTP API are in
[doc/Nodes/piper_tts_server.md](doc/Nodes/piper_tts_server.md).
