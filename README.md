# audio2
Audio transport and processing for ROS2

## Packages

| Package | Description |
|---|---|
| [`audio2`](audio2/README.md) | Metapackage that depends on all of the packages below, with launch files that demonstrate them |
| [`audio2_stream`](audio2_stream/README.md) | Nodes that play and capture audio on Linux (ALSA) and Windows (WASAPI): sound files, text-to-speech, and audio streamed between nodes over topics |
| `audio2_stream_msgs` | Messages for `audio2_stream`: audio chunks, play-file requests and text-to-speech requests |
| [`audio2_samples`](audio2_samples/README.md) | Short public domain (CC0) audio files in many formats and sample rates, for tests and demos |
| `alsa_gain` | Node that sets the gain of audio sources and sinks through ALSA mixer controls (Linux) |
| `alsa_gain_msgs` | Messages for `alsa_gain` |
| [`audio2_espeak_tts`](audio2_espeak_tts/README.md) | espeak-ng (or espeak) text-to-speech: a worker that `audio2_play_node` runs itself (provider `espeak`), and an HTTP server that `audio2_stream` reaches through its `espeak-http` template |
| [`audio2_piper_tts`](audio2_piper_tts/README.md) | [Piper](https://github.com/OHF-Voice/piper1-gpl) text-to-speech: a worker that `audio2_play_node` runs itself (provider `piper`, by default also used when a request names no provider), and an HTTP server that `audio2_stream` reaches through its `piper-http` template |
| [`audio2_kitten_tts`](audio2_kitten_tts/README.md) | [KittenTTS](https://github.com/KittenML/KittenTTS) text-to-speech: a worker that `audio2_play_node` runs itself (provider `kitten`), and an HTTP server that `audio2_stream` reaches through its `kitten-http` template |
| [`audio2_tiny_tts`](audio2_tiny_tts/doc/Nodes/tiny_tts_server.md) | TinyTTS text-to-speech: a worker that `audio2_play_node` runs itself (provider `tiny`), and an OpenAI-compatible HTTP server that `audio2_stream` reaches through its `tiny-http` template |
| `tiny_tts_vendor` | Vendor package that installs [TinyTTS](https://github.com/tronghieuit/tiny-tts) from a pinned upstream commit, and its model checkpoint from a pinned Hugging Face revision, for `audio2_tiny_tts` |
| [`audio2_voca_tts`](audio2_voca_tts/README.md) | [tiny-voca](https://huggingface.co/n4ze3m/tiny-voca) text-to-speech, run with ONNX Runtime (no torch): a worker that `audio2_play_node` runs itself (provider `voca`), and an HTTP server that `audio2_stream` reaches through its `voca-http` template |
| `tiny_voca_vendor` | Vendor package that installs tiny-voca's ONNX model and phonemizer data from a pinned Hugging Face revision, and its phonemizer, [dizione](https://github.com/n4ze3m/dizione), from a pinned upstream commit, for `audio2_voca_tts` |

To get started, see [audio2_stream](audio2_stream/README.md), which covers building and running
the play node. The [`audio2`](audio2/README.md) package's launch files demonstrate the
packages' features.

## Licenses

Packages are licensed individually; see each `package.xml`. Most are Apache-2.0,
`audio2_piper_tts` is GPL-3.0-only, and `audio2_samples` is CC0-1.0.
