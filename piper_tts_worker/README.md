# piper_tts_worker

[Piper](https://github.com/OHF-Voice/piper1-gpl) text-to-speech for `audio2_play_node`, as a
text-to-speech [worker](../audio2_stream/doc/tts_worker_protocol.md) that the node runs itself.
It registers provider `piper`.

Piper's neural voices sound natural and run comfortably on a CPU. Each voice is loaded the first
time it is used and then stays loaded, so only the first request for a voice waits for it.

This package is GPL-3.0-only, because it uses Piper (piper1-gpl), which is GPL-3.0.
`piper_tts_server` offers Piper as an HTTP server instead.

## Installing

Piper is installed with pip (`pip_requirements.txt`):

```bash
pip install piper-tts
```

Build the package along with `audio2_stream`:

```bash
colcon build --packages-up-to audio2_stream piper_tts_worker
source install/setup.bash
```

## Voices

A voice is a pair of files, `VOICE.onnx` and `VOICE.onnx.json`. By default the worker looks for
them in the folder `piper` in `audio2_play_node`'s working directory. Download one with Piper's
tool, for example:

```bash
python3 -m piper.download_voices --download-dir piper en_US-amy-medium
```

The [list of voices](https://huggingface.co/rhasspy/piper-voices) has samples of each.

## Use

With `audio2_play_node` running:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello there. How are you today?', provider: {name: 'piper', voice: 'en_US-amy-medium'}}"
```

`provider.voice` names the voice; when it is empty, the worker's `--voice` is used
(`en_US-amy-medium`). The node starts the worker on the first `piper` request (or at startup,
with `-p tts_preload:="['piper']"`), and it then stays running. The default voice is loaded
when the worker starts, if it is installed.

## Options

The worker's options are fixed when it is installed, in `resource/piper` (`"args"`; see the
worker protocol). Run `ros2 run piper_tts_worker piper_tts_worker --help` to list them:

| Option | Meaning |
|---|---|
| `--data-dir` | Folder of voices; may be given more than once (default: `piper`, in the working directory) |
| `--voice` | Voice for requests that do not name one (default: `en_US-amy-medium`) |
| `--download` | Download voices that are not installed, into the first data folder |
| `--cuda` | Run the voices with CUDA |
