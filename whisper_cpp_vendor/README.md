# whisper_cpp_vendor

Vendor package for [whisper.cpp](https://github.com/ggml-org/whisper.cpp), used by
[`audio2_whisper_stt`](../audio2_whisper_stt/README.md) for speech-to-text. It:

- builds a pinned release of whisper.cpp (v1.9.6) as shared libraries, with its CMake package
  configuration, so `find_package(whisper)` works downstream;
- downloads the `base.en` Whisper model and the Silero voice activity detection model at build
  time, from pinned Hugging Face revisions with checked hashes, and installs them in
  `share/whisper_cpp_vendor/models`;
- installs [`models.txt`](models.txt), the list of models with their URLs, hashes and sizes,
  from which `audio2_whisper_stt` downloads other models when they are first used;
- installs whisper.cpp's sample recording, `share/whisper_cpp_vendor/samples/jfk.wav`, for tests.

## Options

Given with `--cmake-args`:

| Option | Default | Meaning |
|---|---|---|
| `WHISPER_VENDOR_MODELS` | `base.en` | Models to install at build time, separated by semicolons; any in `models.txt` |
| `WHISPER_VENDOR_NATIVE` | `ON` | Optimize for this computer's CPU. Turn off to build for other computers |
| `WHISPER_VENDOR_CUDA` | `OFF` | Build with CUDA. Needs the CUDA toolkit |

```bash
colcon build --packages-select whisper_cpp_vendor \
  --cmake-args -DWHISPER_VENDOR_CUDA=ON "-DWHISPER_VENDOR_MODELS=tiny.en;base.en;small.en"
```

The [`audio2_whisper_stt` README](../audio2_whisper_stt/README.md#installing) has more: the
models and their sizes, CUDA, and how the options persist between builds.

## Updating

- **whisper.cpp:** change `WHISPER_GIT_TAG` in `CMakeLists.txt` to the commit of a release.
- **Models:** change a revision in `models.txt`, and take each file's hash and size from
  `https://huggingface.co/api/models/REPOSITORY/tree/REVISION` (`lfs.oid` and `lfs.size`).

## License

This package's own files are Apache-2.0. whisper.cpp, OpenAI's Whisper models and the Silero
model are MIT; their license texts are installed in `share/whisper_cpp_vendor`
(`LICENSE.whisper.cpp`, `LICENSE.whisper-models`, `LICENSE.silero-vad`).
