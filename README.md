# audio2
Audio transport and processing for ROS2

## Packages

| Package | Description |
|---|---|
| [`audio2_stream`](audio2_stream/README.md) | Nodes that play and capture audio on Linux (ALSA) and Windows (WASAPI): sound files, text-to-speech, and audio streamed between nodes over topics |
| `audio2_stream_msgs` | Messages for `audio2_stream`: audio chunks, play-file requests and text-to-speech requests |
| [`audio2_samples`](audio2_samples/README.md) | Short public domain (CC0) audio files in many formats and sample rates, for tests and demos |
| `alsa_gain` | Node that sets the gain of audio sources and sinks through ALSA mixer controls (Linux) |
| `alsa_gain_msgs` | Messages for `alsa_gain` |
| [`espeak_tts`](espeak_tts/README.md) | espeak-ng (or espeak) text-to-speech: a worker that `audio2_play_node` runs itself (provider `espeak`, also used when a request names no provider), and an HTTP server that `audio2_stream` reaches through its `espeak-http` template |
| [`piper_tts_worker`](piper_tts_worker/README.md) | [Piper](https://github.com/OHF-Voice/piper1-gpl) text-to-speech as a worker that `audio2_play_node` runs itself: provider `piper` |
| `piper_tts_server` | HTTP text-to-speech server using [Piper](https://github.com/rhasspy/piper); `audio2_stream` reaches it through its `piper-http` TTS template |
| [`kitten_tts`](kitten_tts/README.md) | [KittenTTS](https://github.com/KittenML/KittenTTS) text-to-speech: a worker that `audio2_play_node` runs itself (provider `kitten-tts`), and an HTTP server that `audio2_stream` reaches through its `kitten-tts-http` template |
| `tiny_tts_server` | TinyTTS text-to-speech: a worker that `audio2_play_node` runs itself (provider `tiny-tts`), and an OpenAI-compatible HTTP server that `audio2_stream` reaches through its `tiny-tts-http` template |
| `tiny_tts_vendor` | Vendor package that installs [TinyTTS](https://github.com/tronghieuit/tiny-tts) from a pinned upstream commit, and its model checkpoint from a pinned Hugging Face revision, for `tiny_tts_server` |

To get started, see [audio2_stream](audio2_stream/README.md), which covers building and running
the play node.

## Licenses

Packages are licensed individually; see each `package.xml`. Most are Apache-2.0,
`piper_tts_server` and `piper_tts_worker` are GPL-3.0-only, and `audio2_samples` is CC0-1.0.
