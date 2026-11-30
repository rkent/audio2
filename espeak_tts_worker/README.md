# espeak_tts_worker

[espeak-ng](https://github.com/espeak-ng/espeak-ng) (or the older espeak) text-to-speech for
`audio2_play_node`, as a text-to-speech
[worker](../audio2_stream/doc/tts_worker_protocol.md) that the node runs itself. It registers
provider `espeak`, which is also the provider used when a `TtsRequest` names none.

espeak is fast, small and speaks many languages, but sounds robotic; it suits status messages
and testing. For more natural speech, see `tiny_tts_server` or `piper_tts_server`.

## Installing

espeak-ng (preferred) or espeak must be installed:

```bash
sudo apt install espeak-ng
```

Build the package along with `audio2_stream`:

```bash
colcon build --packages-up-to audio2_stream espeak_tts_worker
source install/setup.bash
```

## Use

With `audio2_play_node` running, either of these speaks with espeak:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest "{text: 'Hello from audio two'}"
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Bonjour', provider: {name: 'espeak', voice: 'fr'}}"
```

The node starts the worker on the first such request (or at startup, with
`-p tts_preload:="['espeak']"`), and it then stays running. For each request the worker runs
espeak once, and the audio plays as espeak produces it.

`provider.voice` is passed to espeak's `-v` option: a language such as `en-us` or `fr`, a voice
name, or a language with a variant such as `en+f3`. `espeak-ng --voices` lists them. An empty
voice uses the worker's `--voice` option, or espeak's default.

## Options

The worker's options are fixed when it is installed, in `resource/espeak` (`"args"`; see the
worker protocol). Run `ros2 run espeak_tts_worker espeak_tts_worker --help` to list them:

| Option | Meaning |
|---|---|
| `--program` | espeak program to run (default: `espeak-ng`, or else `espeak`) |
| `--voice` | Voice for requests that do not name one (default: espeak's) |
| `--speed` | Speed in words per minute (default: espeak's, 175) |
