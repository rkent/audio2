# audio2_wlk_stt

[WhisperLiveKit](https://github.com/QuentinFuxa/WhisperLiveKit) speech-to-text for
`audio2_stt_node`. WhisperLiveKit runs Whisper and other speech recognition models, with a
choice of backends (faster-whisper, OpenAI's Whisper code, MLX on Apple silicon, and others)
and streaming policies.

For now this package has one form:

- **HTTP server** (`wlk_stt_server`): a ROS node serving OpenAI's
  [`/v1/audio/transcriptions`](https://platform.openai.com/docs/api-reference/audio/createTranscription)
  request, a whole recording at a time. `audio2_stt_node` reaches it through its `wlk`
  template, which sends each utterance it hears (see
  [HTTP providers](../audio2_stream/doc/Nodes/audio2_stt_node.md#http-providers)), and other
  programs that make OpenAI's request can use it too.

## Installing

WhisperLiveKit is installed with pip (`pip_requirements.txt`). It brings FastAPI, uvicorn,
soundfile, librosa, faster-whisper and torch, and needs Python 3.11 to 3.13: of the ROS
distros, jazzy and kilted (Python 3.12) have one, but not humble (3.10) or lyrical and rolling
(3.14). It is tested on jazzy. `pip_requirements.txt` takes the CPU build
of torch, and keeps librosa and scipy at versions that work with Ubuntu 24.04's numpy 1.26:

```bash
pip install -r audio2_wlk_stt/pip_requirements.txt
colcon build --packages-up-to audio2_stream audio2_wlk_stt
source install/setup.bash
```

The package builds without WhisperLiveKit, but the server then cannot start, and its tests of
the engine are skipped.

## Running

```bash
ros2 run audio2_wlk_stt wlk_stt_server
```

It loads the model (downloading it into `.cache/whisperlivekit` the first time), then listens
on port 8000, which the `wlk` template expects. Then:

```bash
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=wlk
```

or, with the microphone and echo cancellation:

```bash
ros2 launch audio2 stt.launch.py provider:=wlk
```

audio2's `stt_wlk.launch.py` runs it all: it starts the server, and once the server listens,
the microphone and `audio2_stt_node` with the `wlk` provider:

```bash
ros2 launch audio2 stt_wlk.launch.py model:=small
```

The server can be tried on its own, with a sound file:

```bash
curl 127.0.0.1:8000/v1/audio/transcriptions -F file=@speech.wav -F response_format=verbose_json
```

## HTTP API

| Request | Reply |
|---|---|
| `POST /v1/audio/transcriptions`, `multipart/form-data` with the audio in `file`, and optionally `language`, `prompt` and `response_format` | The transcript, as `response_format` says (below) |
| `GET /v1/models` | The model, as OpenAI lists models |
| `GET /health` | `{"status": "ok", "engine": "wlk", "model": "...", "backend": "...", "language": "..."}` |

`file` is any sound file libsndfile reads, such as WAV, FLAC, Ogg or MP3; it is converted to
16 kHz mono. `language` is a code such as `en`; without it, or with `auto`, the server's
`language` is used, which by default detects it. `prompt` is text that precedes the speech, for
backends that take one; others reply with status 400. `model` and OpenAI's other fields are
accepted and ignored: the server has one model, loaded when it starts.

| `response_format` | Reply |
|---|---|
| `json` (the default) | `{"text": "..."}` |
| `verbose_json` | `{"task": "transcribe", "language": "en", "duration": 11.0, "text": "...", "segments": [...]}`. Each segment has `id`, `start`, `end` and `text`, and `avg_logprob` when the backend gives the probabilities of its words (faster-whisper does; the default, simulstreaming, does not). `language` is the language of the request (or the server's `language` parameter), or else the one detected, and is left out if neither is known. The default backend detects the language only once it has heard 2 seconds of speech, so a shorter utterance has none (`audio2_stt_node` then gives its `stt_language`) |
| `text` | The text alone |

A bad request gets a 4xx status, and a failure a 5xx status, each with OpenAI's
`{"error": {"message": "...", "type": "..."}}`.

Each request is transcribed as WhisperLiveKit's own `/v1/audio/transcriptions` does it: its
audio is streamed through a WhisperLiveKit `AudioProcessor` of its own, as fast as it takes it,
and the text of its last result is the transcript. Requests can overlap; they share the model.
WhisperLiveKit's own server (`wlk-server`) differs in what it replies: its `verbose_json` has
no `avg_logprob`, and gives `"language": "unknown"` unless the request names one.

## Parameters

WhisperLiveKit is configured by the command-line options of its own server (run
`wlk --help`). The common ones have parameters; `extra_args` passes any others. All are read
when the node starts.

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `host` | string | `127.0.0.1` | Address to listen on. The default serves only this computer; `0.0.0.0` serves the network, to anyone who can reach it (there is no authentication) |
| `port` | integer | `8000` | Port to listen on |
| `model` | string | `base` | Whisper model (`--model`): `tiny.en`, `tiny`, `base.en`, `base`, `small`, ..., `large-v3-turbo` |
| `language` | string | `""` | Language of requests that give none (`--lan`): a code such as `en`, or empty for WhisperLiveKit's default, `auto`, which detects it |
| `backend` | string | `""` | Backend (`--backend`), such as `faster-whisper` or `whisper`. Empty for WhisperLiveKit's default, `auto` |
| `backend_policy` | string | `""` | Streaming policy (`--backend-policy`): `simulstreaming` or `localagreement`. Empty for WhisperLiveKit's default, `simulstreaming` |
| `model_cache_dir` | string | `.cache/whisperlivekit` | Folder of downloaded models (`--model_cache_dir`), relative to the working directory unless absolute. Empty for WhisperLiveKit's default. The default backend keeps only the Whisper model here: the faster-whisper copy it encodes with is kept in Hugging Face's cache (`~/.cache/huggingface`) |
| `device` | string | `cpu` | `cpu`, or `auto` to use a GPU when CUDA finds one. WhisperLiveKit has no setting of its own for this: `cpu` hides the GPUs from the node's process (`CUDA_VISIBLE_DEVICES`). `auto` needs CUDA's libraries, which the CPU build of torch does not bring; without them, loading the model fails with an error such as `libcublas.so.12 is not found` |
| `extra_args` | string[] | `[]` | More of WhisperLiveKit's options, such as `["--no-vac"]` or `["--rest-timeout", "300"]` |
| `debug` | bool | `false` | Log at debug level, WhisperLiveKit's messages too |

```bash
# faster-whisper, with the confidence of each result
ros2 run audio2_wlk_stt wlk_stt_server --ros-args \
  -p model:=small.en -p backend:=faster-whisper -p backend_policy:=localagreement
```

## Tests

The tests of the HTTP API use a stand-in for the engine, and need FastAPI, httpx and soundfile.
The tests of the real engine download a model, so they run only when the environment variable
`AUDIO2_WLK_TEST_CACHE` names a folder to keep it in, and with WhisperLiveKit and
`whisper_cpp_vendor` (for its recording `jfk.wav`) installed:

```bash
AUDIO2_WLK_TEST_CACHE=$PWD/.cache/whisperlivekit colcon test --packages-select audio2_wlk_stt
```

## Licenses

This package and WhisperLiveKit are Apache-2.0. The models have licenses of their own:
OpenAI's Whisper models are MIT.
