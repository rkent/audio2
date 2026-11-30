# audio2_kitten_tts

[KittenTTS](https://github.com/KittenML/KittenTTS) text-to-speech for `audio2_play_node`, in two
forms that share one engine:

- **Worker** (`kitten_tts_worker`, provider `kitten-tts`): a text-to-speech
  [worker](../audio2_stream/doc/tts_worker_protocol.md) that `audio2_play_node` starts and
  keeps running itself. Speech plays a sentence at a time, as it is synthesized. No server needs
  to be started.
- **HTTP server** (`kitten_tts_server`): a ROS node serving a small HTTP API, which
  `audio2_play_node` reaches through its `kitten-tts-http` template, and other programs can use
  too.

The default model, `KittenML/kitten-tts-2-nano`, is small (17M parameters per language), speaks
eight languages (English, German, Spanish, Italian, Portuguese, Russian, Hindi and French), and
runs with ONNX Runtime on a CPU at about ten times real time. It and `kitten-tts-2-mini` are
Apache-2.0. The large `KittenML/kitten-tts-2` model works too, but needs a GPU or about 6 GB of
memory, and is under the Stellon Labs Community License, not Apache-2.0: check its terms before
using it.

## Installing

KittenTTS and spaCy's English model are installed with pip (`pip_requirements.txt`):

```bash
pip install "kittenml>=0.9.8,<0.10" \
  https://github.com/explosion/spacy-models/releases/download/en_core_web_sm-3.8.0/en_core_web_sm-3.8.0-py3-none-any.whl
```

Without the spaCy model, KittenTTS tries to install it with pip the first time it speaks
English, and fails where pip may not install into the system Python.

Build the package along with `audio2_stream`:

```bash
colcon build --packages-up-to audio2_stream audio2_kitten_tts
source install/setup.bash
```

The model is downloaded from Hugging Face the first time it is loaded (about 20 MB per
language for the nano model), into Hugging Face's cache (`~/.cache/huggingface`) unless a cache
folder is given. Loading takes a few seconds more the first time, as the text front end warms up.

## Voices

Voices are named by the model. For the multilingual KittenTTS 2 models:

| Voice | Meaning |
|---|---|
| `Eleanor` | A voice by name (any case); its language is the one that has the name |
| `de:Paul` | A voice of one language, for names more than one language has |
| `de` | The first voice of a language |
| (empty) | The worker's or server's default voice, or else the model's (its first English voice) |

The worker lists the model's voices, as `LANGUAGE:NAME`, when it starts, and the server at
`GET /voices`. The nano model's English voices are Eleanor, Martha, Serena, Iris, Grace, Edith,
Otis, Vincent, Max and Danny. The legacy 0.8 models (`KittenML/kitten-tts-nano-0.8-int8` and
others) speak English only, with the voices Bella, Jasper, Luna, Bruno, Rosie, Hugo, Kiki and Leo.

## Worker: provider `kitten-tts`

With `audio2_play_node` running:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello there. How are you today?', provider: {name: 'kitten-tts', voice: 'Eleanor'}}"
```

The node starts the worker on the first such request (or at startup, with
`-p tts_preload:="['kitten-tts']"`), and it then stays loaded. The worker's options are fixed
when it is installed, in `resource/kitten-tts` (`"args"`; see the worker protocol). Run
`ros2 run audio2_kitten_tts kitten_tts_worker --help` to list them:

| Option | Meaning |
|---|---|
| `--model` | Hugging Face model id, or the folder of a downloaded model (default: `KittenML/kitten-tts-2-nano`) |
| `--voice` | Voice for requests that do not name one (default: the model's) |
| `--speed` | Speech speed: 1.0 normal, 1.5 faster, 0.7 slower |
| `--backend` | KittenTTS backend, such as `torch` or `cuda` (default: ONNX Runtime on the CPU) |
| `--cache-dir` | Where downloaded models are kept (default: Hugging Face's cache) |

## HTTP server

```bash
ros2 run audio2_kitten_tts kitten_tts_server
```

It loads the model, then listens on port 5002, which the `kitten-tts-http` template in
`audio2_stream` expects:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello from the server.', provider: {name: 'kitten-tts-http', voice: 'Max'}}"
```

| Request | Reply |
|---|---|
| `POST /` with JSON `{"text": "...", "voice": "...", "speed": 1.0}` (`"input"` is accepted in place of `"text"`, as OpenAI names it; `voice` and `speed` are optional) | The speech, as a 16-bit mono WAV file at 24000 Hz; or status 400 and `{"error": "..."}` |
| `GET /voices` | `{"voices": ["en:Eleanor", ...]}` |
| `GET /health` | `{"status": "ok", "engine": "kitten-tts", "model": "..."}` |

ROS parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `host` | `0.0.0.0` | Address to listen on |
| `port` | `5002` | Port to listen on |
| `model` | `KittenML/kitten-tts-2-nano` | As the worker's `--model` |
| `voice` | `''` | As the worker's `--voice` |
| `speed` | `1.0` | Speed for requests that do not give one |
| `backend` | `''` | As the worker's `--backend` |
| `cache_dir` | `''` | As the worker's `--cache-dir` |
| `debug` | `false` | Log at debug level |

## Tests

The worker, server and engine are tested against a stand-in for KittenTTS (`test/fakes`), so
those tests need no model. `test/test_kitten_tts_model.py` tests the real default model, if
`kittenml` is installed and the model can be downloaded.
