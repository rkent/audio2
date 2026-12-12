# audio2_espeak_tts

[espeak-ng](https://github.com/espeak-ng/espeak-ng) (or the older espeak) text-to-speech for
`audio2_play_node`, in two forms that share one engine:

- **Worker** (`espeak_tts_worker`, provider `espeak`): a text-to-speech
  [worker](../audio2_stream/doc/tts_worker_protocol.md) that `audio2_play_node` starts and keeps
  running itself. To use it for a `TtsRequest` that names no provider, set the node's
  `tts_default_provider` parameter to `espeak` (the default is `flite`; if flite is not
  built, the first installed worker, such as espeak, is used instead, with a warning). Speech plays as espeak produces it. No server needs to be started.
- **HTTP server** (`espeak_tts_server`): a ROS node serving a small HTTP API, which
  `audio2_play_node` reaches through its `espeak-http` template, and other programs can use too.

espeak is fast, small and speaks many languages, but sounds robotic; it suits status messages
and testing. For more natural speech, see `audio2_piper_tts` or `audio2_voca_tts`.

This package is GPL-3.0-or-later, as espeak-ng and espeak are GPL-3.0.

## Installing

espeak-ng (preferred) or espeak must be installed:

```bash
sudo apt install espeak-ng
```

Build the package along with `audio2_stream`:

```bash
colcon build --packages-up-to audio2_stream audio2_espeak_tts
source install/setup.bash
```

## Voices

The voice is passed to espeak's `-v` option: a language such as `en-us` or `fr`, a voice name, or
a language with a variant such as `en+f3`. `espeak-ng --voices` lists them; the worker reports
the languages when it starts, and the server at `GET /voices`. An empty voice uses the worker's
or server's default voice, or else espeak's.

## Worker: provider `espeak`

With `audio2_play_node` running, either of these speaks with the worker:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest "{text: 'Hello from audio two'}"
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Bonjour', provider: {name: 'espeak', voice: 'fr'}}"
```

The node starts the worker on the first such request (or at startup, with
`-p tts_preload:="['espeak']"`), and it then stays running. For each request the worker runs
espeak once, and the audio plays as espeak produces it.

The worker's options are fixed when it is installed, in `resource/espeak` (`"args"`; see the
worker protocol). Run `ros2 run audio2_espeak_tts espeak_tts_worker --help` to list them:

| Option | Meaning |
|---|---|
| `--program` | espeak program to run (default: `espeak-ng`, or else `espeak`) |
| `--voice` | Voice for requests that do not name one (default: espeak's) |
| `--speed` | Speed in words per minute (default: espeak's, 175) |

## HTTP server

```bash
ros2 run audio2_espeak_tts espeak_tts_server
```

It listens on port 5003, which the `espeak-http` template in `audio2_stream` expects:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello from the server.', provider: {name: 'espeak-http', voice: 'en-us'}}"
```

| Request | Reply |
|---|---|
| `POST /` with JSON `{"text": "...", "voice": "...", "speed": 175}` (`"input"` is accepted in place of `"text"`, as OpenAI names it; `voice` and `speed`, in words per minute, are optional) | The speech, as a WAV file (16-bit mono at 22050 Hz from espeak-ng); status 400 and `{"error": "..."}` for a bad request; or status 500 if espeak fails, as it does for an unknown voice |
| `GET /voices` | `{"voices": ["af", "en", "en-us", ...]}` |
| `GET /health` | `{"status": "ok", "engine": "espeak", "program": "/usr/bin/espeak-ng"}` |

ROS parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `host` | `127.0.0.1` | Address to listen on. The default serves only this computer; `0.0.0.0` serves the network, to anyone who can reach it (there is no authentication) |
| `port` | `5003` | Port to listen on |
| `program` | `''` | As the worker's `--program` |
| `voice` | `''` | As the worker's `--voice` |
| `speed` | `0` | Words per minute for requests that do not give a speed; 0 for espeak's default |
| `debug` | `false` | Log at debug level |

## Tests

The worker is tested against a stand-in for espeak, and the server against a stand-in engine, so
those tests need no espeak. Tests that use the real espeak run if it is installed.
