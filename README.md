# audio2
Audio transport and processing for ROS2

## Packages

| Package | Description |
|---|---|
| [`audio2`](audio2/README.md) | Metapackage that depends on all of the packages below but `audio2_audio_common`, and on [`alsa_gain`](https://github.com/rkent/alsa_gain), with launch files that demonstrate them |
| [`audio2_stream`](audio2_stream/README.md) | Nodes that play and capture audio on Linux (ALSA), Windows (WASAPI) and macOS (Core Audio): sound files, text-to-speech, speech-to-text, and audio streamed between nodes over topics |
| `audio2_stream_msgs` | Messages for `audio2_stream`: audio chunks, play-file requests, text-to-speech requests and speech-to-text results |
| [`audio2_samples`](audio2_samples/README.md) | Short public domain (CC0) audio files in many formats and sample rates, for tests and demos |
| [`audio2_espeak_tts`](audio2_espeak_tts/README.md) | espeak-ng (or espeak) text-to-speech: a worker that `audio2_play_node` runs itself (provider `espeak`), and an HTTP server that `audio2_stream` reaches through its `espeak-http` template |
| [`audio2_piper_tts`](audio2_piper_tts/README.md) | [Piper](https://github.com/OHF-Voice/piper1-gpl) text-to-speech: a worker that `audio2_play_node` runs itself (provider `piper`), and an HTTP server that `audio2_stream` reaches through its `piper-http` template |
| [`audio2_voca_tts`](audio2_voca_tts/README.md) | [tiny-voca](https://huggingface.co/n4ze3m/tiny-voca) text-to-speech, run with ONNX Runtime (no torch): a worker that `audio2_play_node` runs itself (provider `voca`), and an HTTP server that `audio2_stream` reaches through its `voca-http` template |
| [`audio2_whisper_stt`](audio2_whisper_stt/README.md) | [whisper.cpp](https://github.com/ggml-org/whisper.cpp) speech-to-text: an engine plugin of `audio2_stt_node` (provider `whisper`, its default), which finds speech with a voice activity detector and transcribes each utterance |
| [`audio2_sherpa_stt`](audio2_sherpa_stt/README.md) | [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) speech-to-text: an engine plugin of `audio2_stt_node` (provider `sherpa`), with a choice of models: Moonshine (the default), streaming Zipformer, which transcribes as speech goes on, and Parakeet. Also text-to-speech for `audio2_play_node` (provider `sherpa`) with Kyutai's Pocket TTS, which speaks like a recording |
| [`audio2_audio_common`](audio2_audio_common/README.md) | Bridges between audio2 streams and [audio_common](https://github.com/ros-drivers/audio_common)'s raw audio (`audio_common_msgs/AudioData`), in both directions, so audio2 and audio_common nodes work together. Not in the `audio2` metapackage, so that audio2 does not need audio_common |
| [`audio2_websocket`](audio2_websocket/README.md) | The `websocket` audio transport: audio2's streams of audio chunks over WebSocket connections (one binary message a chunk), so programs that do not run ROS, such as a browser page or a small device, can send audio to audio2's speech-to-text, play and record nodes, or receive it from its capture and play-remote nodes |
| [`audio2_wlk_stt`](audio2_wlk_stt/README.md) | [WhisperLiveKit](https://github.com/QuentinFuxa/WhisperLiveKit) speech-to-text: an HTTP server, `wlk_stt_server`, with OpenAI's `/v1/audio/transcriptions` request, which `audio2_stt_node` reaches through its `wlk` template |
| [`ixwebsocket_vendor`](ixwebsocket_vendor/README.md) | Vendor package that builds a pinned release (v13.0.0) of [IXWebSocket](https://github.com/machinezone/IXWebSocket), a C++ WebSocket client and server, as a static library without TLS or zlib, for `audio2_websocket` |
| [`sherpa_onnx_vendor`](sherpa_onnx_vendor/README.md) | Vendor package that builds a pinned release of sherpa-onnx, with ONNX Runtime, for `audio2_sherpa_stt`, and installs its catalog of models, each downloaded from a pinned source when it is first used |
| [`whisper_cpp_vendor`](whisper_cpp_vendor/README.md) | Vendor package that builds a pinned release of whisper.cpp for `audio2_whisper_stt`, which downloads Whisper models from a pinned Hugging Face revision when they are first used |
| `tiny_voca_vendor` | Vendor package that installs tiny-voca's ONNX model and phonemizer data from a pinned Hugging Face revision, and its phonemizer, [dizione](https://github.com/n4ze3m/dizione), from a pinned upstream commit, for `audio2_voca_tts` |

`alsa_gain` and `alsa_gain_msgs`, which report and set the gain of ALSA mixer controls and help set
up a mike's gain (Linux), are in their own repository, [alsa_gain](https://github.com/rkent/alsa_gain).
The `audio2` metapackage needs them: `vcs import src < src/audio2/audio2.repos` clones it.

To get started, see [audio2_stream](audio2_stream/README.md), which covers building and running
the play node. The [`audio2`](audio2/README.md) package's launch files demonstrate the
packages' features.

## Licenses

Packages are licensed individually; see each `package.xml`. Most are Apache-2.0,
`audio2_espeak_tts` and `audio2_piper_tts` are GPL-3.0-or-later, and `audio2_samples` is CC0-1.0.
