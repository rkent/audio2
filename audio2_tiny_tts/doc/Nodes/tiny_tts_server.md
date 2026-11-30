# tiny_tts_server

## Description

ROS2 node that runs the TinyTTS (Text-to-Speech) HTTP server using ROS parameters.
This node provides a Flask-based web API for text-to-speech synthesis using the
[TinyTTS](https://github.com/tronghieuit/tiny-tts) engine — an ultra-lightweight
(~1.6M parameter) English TTS model that runs comfortably on CPU.

The HTTP API is compatible with the OpenAI text-to-speech protocol used by the
`audio2_play_node` in `audio2_stream`.

TinyTTS and its `G.pth` model checkpoint are provided by the `tiny_tts_vendor` package,
which installs TinyTTS from a pinned upstream commit and the checkpoint from a pinned
Hugging Face revision. TinyTTS's own Python dependencies (torch, g2p-en, transformers and
others) are installed with pip.

A checkpoint must be for the same version of the model as the TinyTTS code. TinyTTS itself
loads one that is not by skipping the weights that do not fit, and then produces noise, so
the server and the worker check the checkpoint when they load it and fail with an error
instead.

## Worker: provider `tiny-tts`

The package also installs `tiny_tts_worker`, which `audio2_play_node` runs itself as a
text-to-speech [worker](../../../audio2_stream/doc/tts_worker_protocol.md): no HTTP server
needs to be started. Select it with provider name `tiny-tts`:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello there. How are you today?', provider: {name: 'tiny-tts'}}"
```

The node starts the worker on the first such request (or at startup, with
`-p tts_preload:="['tiny-tts']"`), and it then stays loaded. The text is split into
sentences, and each sentence plays as soon as it has been synthesized. TinyTTS surrounds each
sentence with silence (about 0.2 s before and 0.4 s after), so the worker trims it and puts a
fixed pause between sentences instead, close to the pause TinyTTS makes within one text; this
also starts the speech sooner. `provider.voice` selects the speaker, as for the server. Unlike
the server, the worker needs neither Flask nor waitress. Its options (`--checkpoint`,
`--speaker`, `--speed`, `--sentence-pause` in seconds, default 0.2, and `--cuda`) can be added
as `args` in the package's `resource/tiny-tts` registration.

The HTTP server below remains available, for clients other than `audio2_play_node` or for
running TinyTTS on another machine (provider `tiny-tts-http`).

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `host` | string | `"0.0.0.0"` | Host address for the HTTP server |
| `port` | integer | `5001` | Port number for the HTTP server |
| `checkpoint` | string | `""` | Path to a `G.pth` checkpoint file. If empty, uses the one installed by `tiny_tts_vendor`, or else downloads it from Hugging Face |
| `speaker` | string | `"MALE"` | Default speaker ID (`"MALE"` is the only built-in speaker) |
| `speed` | double | `1.0` | Default speech speed (1.0=normal, 1.5=faster, 0.7=slower) |
| `sentence_pause` | double | `0.2` | Seconds of silence between sentences, which are synthesized one at a time and trimmed of TinyTTS's own silence, as by the worker |
| `cuda` | bool | `false` | Enable CUDA GPU acceleration |
| `debug` | bool | `false` | Enable debug logging |

## Example Usage

```bash
# Run with default parameters (uses the checkpoint installed by tiny_tts_vendor)
ros2 run audio2_tiny_tts tiny_tts_server

# Run on a custom port with a local checkpoint
ros2 run audio2_tiny_tts tiny_tts_server --ros-args \
  -p port:=5001 \
  -p checkpoint:="/path/to/G.pth"

# Run with CUDA acceleration
ros2 run audio2_tiny_tts tiny_tts_server --ros-args \
  -p cuda:=true

# Run with slower, more deliberate speech
ros2 run audio2_tiny_tts tiny_tts_server --ros-args \
  -p speed:=0.8
```

## HTTP API Endpoints

The node exposes the following HTTP endpoints:

### `POST /` — Synthesize speech

Accepts a JSON body. Supports both the OpenAI TTS field names and the piper_tts_server
field names for compatibility:

| Field | Type | Description |
|-------|------|-------------|
| `input` or `text` | string | **Required.** Text to synthesize |
| `voice` or `speaker` | string | Speaker name (default: `"MALE"`) |
| `speed` | float | Speech speed multiplier (default: `1.0`) |

Returns `audio/wav` bytes. The body is read as JSON whatever its content type. A bad request (no text, or a `speed` that is not a positive number) gets status 400 and `{"error": "..."}`; a failure of the engine, status 500.

**Example request:**
```bash
curl -X POST http://localhost:5001/ \
  -H 'Content-Type: application/json' \
  -d '{"input": "Hello world", "speed": 1.0}' \
  --output hello.wav
```

### `GET /voices`, `GET /speakers` — List available speakers

`/voices` returns `{"voices": [...]}`, as the other audio2 text-to-speech servers do; `/speakers`
returns the same list as:

```json
{"speakers": ["MALE"]}
```

### `GET /health` — Health check

```json
{"status": "ok", "engine": "tiny-tts"}
```

## Audio Output Format

- **Sample rate:** 44,100 Hz
- **Channels:** Mono (1)
- **Bit depth:** 16-bit PCM
- **Container:** WAV
