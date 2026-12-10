# piper_tts_server

## Description

ROS2 node that runs the Piper TTS (Text-to-Speech) HTTP server using ROS parameters. This node provides a Flask-based web API for text-to-speech synthesis using the Piper voice models. It supports multiple voices, voices with several speakers, downloading voices when they are first requested, and Piper's synthesis settings.

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `host` | string | `"127.0.0.1"` | Host address for the HTTP server. The default serves only this computer; `"0.0.0.0"` serves the network, to anyone who can reach it (there is no authentication) |
| `port` | integer | `5000` | Port number for the HTTP server |
| `model` | string | `"en_US-joe-medium"` | Default voice model to use for TTS |
| `speaker` | integer | `-1` | Speaker ID for multi-speaker models, for requests that name none (-1: the first speaker) |
| `length_scale` | double | `-1.0` | Speech speed adjustment (-1.0 to use model default) |
| `noise_scale` | double | `-1.0` | Noise level for synthesis (-1.0 to use model default) |
| `noise_w_scale` | double | `-1.0` | Noise width scale for synthesis (-1.0 to use model default) |
| `cuda` | bool | `false` | Enable CUDA acceleration for synthesis |
| `sentence_silence` | double | `0.0` | Silence duration (seconds) between sentences |
| `data_dir` | string[] | `[str(Path.cwd() / '.cache/piper_tts')]` | Directories to search for voice models |
| `download_dir` | string | `""` | Directory for downloading voice models (defaults to first data_dir) |
| `debug` | bool | `false` | Enable debug logging |
| `auto_download_voices` | bool | `true` | Automatically download requested voices if not found locally |

## Example Usage

```bash
# Run with default parameters
ros2 run audio2_piper_tts piper_tts_server

# Run with custom model and port
ros2 run audio2_piper_tts piper_tts_server --ros-args \
  -p model:="en_US-john-medium" \
  -p port:=8080

# Run with CUDA acceleration
ros2 run audio2_piper_tts piper_tts_server --ros-args \
  -p cuda:=true

# Run with custom data directory
ros2 run audio2_piper_tts piper_tts_server --ros-args \
  -p data_dir:="['/path/to/voices']"
```

## HTTP API Endpoints

The node exposes the following HTTP endpoints:

- `POST /` - Synthesize speech from text (returns WAV audio). The JSON body has `text` (or `input`), and optionally `voice`, `speed` (1.0 normal, 1.5 faster), `speaker` (a name) or `speaker_id` (a number) for voices with several speakers, `length_scale`, `noise_scale` and `noise_w_scale`. It is read as JSON whatever its content type. A bad request gets status 400 and `{"error": "..."}`: this includes a voice that is not installed (and could not be downloaded), and a speaker the voice does not have.
- `GET /voices` - `{"voices": [...]}`, the names of the installed voices
- `GET /health` - `{"status": "ok", "engine": "piper"}`

Unlike Piper's own `http_server.py`, the server does not fall back to the default voice for an unknown voice, and has no `/all-voices` or `/download` routes: voices are downloaded when first requested (see `auto_download_voices`), or with `python3 -m piper.download_voices`.
