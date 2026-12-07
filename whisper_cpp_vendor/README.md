# whisper_cpp_vendor

Vendor package for [whisper.cpp](https://github.com/ggml-org/whisper.cpp), used by
[`audio2_whisper_stt`](../audio2_whisper_stt/README.md) for speech-to-text. It:

- builds a pinned release of whisper.cpp (v1.9.6) as shared libraries, with its CMake package
  configuration, so `find_package(whisper)` works downstream;
- installs `model_sources.txt`: the pinned Hugging Face revisions that `audio2_whisper_stt`
  downloads models from when they are first used. The models are listed at
  [whisper.cpp's repository](https://huggingface.co/ggerganov/whisper.cpp/tree/5359861c739e955e79d9a303bcbc70fb988958b1);
- carries no model by default. With `WHISPER_VENDOR_INSTALL_MODELS`, it downloads the default
  `base.en` model and the Silero voice activity detection model at build time, with pinned
  hashes, and installs them in `share/whisper_cpp_vendor/models`;
- installs whisper.cpp's sample recording, `share/whisper_cpp_vendor/samples/jfk.wav`, for tests.

## Options

Given with `--cmake-args`:

| Option | Default | Meaning |
|---|---|---|
| `WHISPER_VENDOR_INSTALL_MODELS` | `OFF` | Download `base.en` (148 MB) and the Silero model (0.9 MB) at build time, and install them |
| `WHISPER_VENDOR_NATIVE` | `ON` | Optimize for this computer's CPU. Turn off to build for other computers |
| `WHISPER_VENDOR_CUDA` | `OFF` | Build with CUDA. Needs the CUDA toolkit |

```bash
colcon build --packages-select whisper_cpp_vendor \
  --cmake-args -DWHISPER_VENDOR_CUDA=ON -DWHISPER_VENDOR_INSTALL_MODELS=ON
```

The [`audio2_whisper_stt` README](../audio2_whisper_stt/README.md#installing) has more: the
models and their sizes, CUDA, and how the options persist between builds.

## Updating

- **whisper.cpp:** change `WHISPER_GIT_TAG` in `CMakeLists.txt` to the commit of a release.
- **Models:** change `WHISPER_MODELS_REVISION` or `WHISPER_VAD_REVISION` in `CMakeLists.txt`.
  The hash of the default model that changed (`WHISPER_DEFAULT_MODEL_HASH` or
  `WHISPER_VAD_MODEL_HASH`) changes with it: take it from the file's page at that revision on
  Hugging Face. Other models need nothing: their hashes come from Hugging Face when they are
  downloaded.

## License

This package's own files are Apache-2.0. whisper.cpp, OpenAI's Whisper models and the Silero
model are MIT; their license texts are installed in `share/whisper_cpp_vendor`
(`LICENSE.whisper.cpp`, `LICENSE.whisper-models`, `LICENSE.silero-vad`).
