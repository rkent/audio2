# audio2_voca_tts

[tiny-voca](https://huggingface.co/n4ze3m/tiny-voca) text-to-speech for `audio2_play_node`, in
two forms that share one engine:

- **Worker** (`voca_tts_worker`, provider `voca`): a text-to-speech
  [worker](../audio2_stream/doc/tts_worker_protocol.md) that `audio2_play_node` starts and
  keeps running itself. Speech plays a sentence at a time, as it is synthesized. No server needs
  to be started.
- **HTTP server** (`voca_tts_server`): a ROS node serving a small HTTP API, which
  `audio2_play_node` reaches through its `voca-http` template, and other programs can use too.

tiny-voca is a 4.5M-parameter English model with two voices, F2 (female) and M2 (male), at
24 kHz. It is Apache-2.0, and was trained from scratch on synthetic speech, so no recording of
a real speaker is involved. It loads in a fraction of a second and runs on a CPU about a hundred
times faster than real time.

tiny-voca's own Python code needs PyTorch. This package needs neither PyTorch nor tiny-voca's
code: it runs the model's ONNX export with ONNX Runtime, and converts text to phonemes with
[dizione](https://github.com/n4ze3m/dizione), tiny-voca's phonemizer, which needs only NumPy.
It reads text as tiny-voca does: a sentence at a time (not breaking after "Dr." or "J."), with
a full stop added to text that ends without a mark, and a sentence too long for the model cut
after its commas, or else between words. Each sentence is scaled down if it peaks above 0.99.

## Installing

The model and dizione come from `tiny_voca_vendor`, which downloads them when it is built: the
ONNX model, `config.json` and the phonemizer data from a pinned Hugging Face revision of
`n4ze3m/tiny-voca` (about 27 MB, each file checked against its SHA256), and dizione from a
pinned commit. ONNX Runtime comes from pip, through the rosdep key `python3-onnxruntime-pip`
in `package.xml`, so `rosdep install` installs it (or install it yourself with
`pip install "onnxruntime>=1.17"`). On Ubuntu 24.04 and later, rosdep's pip install needs pip
allowed to install into the system Python, for example with
`sudo pip config --global set install.break-system-packages true`:

```bash
rosdep install -i --from-paths src --rosdistro $ROS_DISTRO -y
colcon build --packages-up-to audio2_stream audio2_voca_tts
source install/setup.bash
```

## Voices

| Voice | Meaning |
|---|---|
| `F2` | Female (the default) |
| `M2` | Male |
| (empty) | The worker's or server's default voice |

Names are matched in any case. Any other name is an error.

## Worker: provider `voca`

With `audio2_play_node` running:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello there. How are you today?', provider: {name: 'voca', voice: 'M2'}}"
```

The node starts the worker on the first such request (or at startup, with
`-p tts_preload:="['voca']"`), and it then stays loaded. The worker's options are fixed when
it is installed, in `resource/voca` (`"args"`; see the worker protocol). Run
`ros2 run audio2_voca_tts voca_tts_worker --help` to list them:

| Option | Meaning |
|---|---|
| `--model-dir` | Folder of the model, laid out as `hf download n4ze3m/tiny-voca` gives it (default: the one `tiny_voca_vendor` installs) |
| `--voice` | Voice for requests that do not name one (default: `F2`) |
| `--speed` | Speech speed: 1.0 normal, 1.5 faster, 0.7 slower |
| `--pitch-shift` | Added to the log of the pitch: 0.058 is about one semitone (default: 0) |
| `--pitch-range` | Scales the pitch movement around its mean (default: 1.0, as predicted) |
| `--sentence-pause` | Seconds of silence added between sentences (default: 0, as the model puts its own silence around each) |
| `--threads` | ONNX Runtime's threads (default: its own choice) |

## HTTP server

```bash
ros2 run audio2_voca_tts voca_tts_server
```

It loads the model, then listens on port 5004, which the `voca-http` template in
`audio2_stream` expects:

```bash
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello from the server.', provider: {name: 'voca-http', voice: 'M2'}}"
```

| Request | Reply |
|---|---|
| `POST /` with JSON `{"text": "...", "voice": "...", "speed": 1.0}` (`"input"` is accepted in place of `"text"`, as OpenAI names it; `voice` and `speed` are optional) | The speech, as a 16-bit mono WAV file at 24000 Hz; or status 400 and `{"error": "..."}` |
| `GET /voices` | `{"voices": ["F2", "M2"]}` |
| `GET /health` | `{"status": "ok", "engine": "voca", "model": "<model folder>"}` |

ROS parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `host` | `127.0.0.1` | Address to listen on. The default serves only this computer; `0.0.0.0` serves the network, to anyone who can reach it (there is no authentication) |
| `port` | `5004` | Port to listen on |
| `model_dir` | `''` | As the worker's `--model-dir` |
| `voice` | `''` | As the worker's `--voice` |
| `speed` | `1.0` | Speed for requests that do not give one |
| `pitch_shift` | `0.0` | As the worker's `--pitch-shift` |
| `pitch_range` | `1.0` | As the worker's `--pitch-range` |
| `sentence_pause` | `0.0` | As the worker's `--sentence-pause` |
| `threads` | `0` | As the worker's `--threads` |
| `debug` | `false` | Log at debug level |

## Tests

The tests use the real model that `tiny_voca_vendor` installs, and are skipped where it, or ONNX
Runtime, is not installed. `test_voca_engine.py` checks that the audio is exactly as long as
tiny-voca's own (PyTorch) sample of the same sentence: the model is the same, and only the
random noise of its source signal differs.

## Licenses

This package is Apache-2.0. tiny-voca's weights and code, and dizione, are Apache-2.0. The
phonemizer data comes from the CMU Pronouncing Dictionary and the Wikipedia Homograph Data;
their licenses are installed with it, in `share/tiny_voca_vendor/model/phonemizer`.
`audio2_voca_tts/text.py` is adapted from tiny-voca's `infer.py`.
