# sherpa_onnx_vendor

Vendor package for [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx), used by
[`audio2_sherpa_stt`](../audio2_sherpa_stt/README.md) for speech-to-text and text-to-speech. It:

- builds a pinned release of sherpa-onnx (v2.0.3): its C and C++ APIs, as shared libraries,
  with speech recognition and text-to-speech, without speaker diarization, programs or Python.
  Its text-to-speech contains no espeak-ng (GPL), which sherpa-onnx dropped in v2.0.0: voices
  that need phonemes, such as Piper's and Kokoro's, take them from the caller
  (`GenerationConfig.phoneme_codepoints`) or from a lexicon file, and those that read text
  themselves, such as PocketTTS, need neither. `audio2_sherpa_stt` speaks with Pocket TTS.
  sherpa-onnx downloads its dependencies when it is configured. On Linux it uses the
  [ONNX Runtime](https://github.com/microsoft/onnxruntime) installed on the computer, if there
  is one (`sudo apt install libonnxruntime-dev`, on Debian 13 and Ubuntu 25.10 and later), and
  otherwise downloads a prebuilt one, which is installed with it (`lib/libonnxruntime.so`).
  Ubuntu 22.04 and 24.04 have no package, so ROS 2 Humble and Jazzy builds download it. On
  macOS and Windows it always downloads one (`bin/onnxruntime.dll` on Windows); see
  `SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME` below. On Windows, that needs care from programs using the libraries: Windows ships
  an old `onnxruntime.dll` of its own in System32, which it finds before the one on PATH, and
  sherpa-onnx cannot use it. A program or plugin must load this package's
  `bin/onnxruntime.dll` by its path before sherpa-onnx's DLLs load, which it delay-loads, as
  `audio2_sherpa_stt` does (`load_onnxruntime()` in `src/OnnxRuntime.cpp`);
- gives CMake targets for them: `find_package(sherpa_onnx_vendor)` then link to
  `sherpa_onnx::cxx_api` (header `sherpa-onnx/c-api/cxx-api.h`, namespace `sherpa_onnx::cxx`)
  or `sherpa_onnx::c_api` (`sherpa-onnx/c-api/c-api.h`);
- installs `share/sherpa_onnx_vendor/models.txt`: the catalog of the models `audio2_sherpa_stt`
  knows by name, for speech recognition and speech synthesis. For each it gives where its files come from, a pinned revision, and each file's
  SHA256 and size, which a download must match. The Zipformer models' `bpe_vocab`,
  `share/sherpa_onnx_vendor/vocab/librispeech-bpe-500.vocab`, is their SentencePiece vocabulary,
  for hotwords. Their downloads do not include it, so it is in this package: made from
  `bpe.model` of `sherpa-onnx-streaming-zipformer-en-2023-06-26` with sherpa-onnx's
  `scripts/export_bpe_vocab.py` (see `licenses/LICENSE.models`);
- carries no model by default. With `SHERPA_ONNX_VENDOR_MODELS`, it downloads models at build
  time, checks their hashes, and installs them in `share/sherpa_onnx_vendor/models/NAME`, along
  with the Silero voice activity detector and a sample recording,
  `share/sherpa_onnx_vendor/samples/librispeech-1089-134686-0000.wav`, for tests.

## Options

Given with `--cmake-args`:

| Option | Default | Meaning |
|---|---|---|
| `SHERPA_ONNX_VENDOR_MODELS` | empty | Models to download and install at build time, separated by `;`, such as `moonshine-tiny-en;zipformer-en`. The first speech recognition model is then `audio2_sherpa_stt`'s default. `pocket-tts-en`, the speech synthesis model, is installed with its voices. Needed for the transcription and speech tests, which download nothing |
| `SHERPA_ONNX_VENDOR_SYSTEM_ONNXRUNTIME` | `ON` on Linux, `OFF` elsewhere | Link to an installed ONNX Runtime (headers in `include/onnxruntime`, as `libonnxruntime-dev` installs them) when sherpa-onnx finds one, rather than downloading the version it was tested with (1.28.2). Without one it downloads as with `OFF`. Tested with Ubuntu 26.04's 1.23.2, which passes with every model in the catalog. Debian's build prints about 600 harmless `Schema error: ... already registered` lines to `std::cerr` when a process loads its first model; audio2_sherpa_stt removes them |
| `SHERPA_ONNX_VENDOR_GPU` | `OFF` | Build with sherpa-onnx's ONNX Runtime for CUDA, for `sherpa.provider:=cuda`. Needs CUDA and cuDNN at run time, of the versions that ONNX Runtime wants. Not tested here |

```bash
colcon build --packages-select sherpa_onnx_vendor \
  --cmake-args "-DSHERPA_ONNX_VENDOR_MODELS=moonshine-tiny-en;zipformer-en"
```

Quote the list, or the shell takes `;` as the end of the command. Options are kept in the
package's CMake cache (`build/sherpa_onnx_vendor/CMakeCache.txt`), so a later plain `colcon
build` keeps them; `--cmake-clean-cache` goes back to the defaults. Changing the list does not
remove models already in the install folder: delete `install/sherpa_onnx_vendor` and build
again for that.

## Updating

- **sherpa-onnx:** change `SHERPA_ONNX_GIT_TAG` in `CMakeLists.txt` to the commit of a release.
  Check that `audio2_sherpa_stt` still builds: the C++ API sometimes gains fields, rarely loses
  them.
- **Models:** edit `models.txt.in`. Each file needs its SHA256 and size at the pinned revision:
  for a file stored with Git LFS, Hugging Face shows them on the file's page, or in
  `https://huggingface.co/api/models/OWNER/REPO?blobs=true`; for a small file kept in Git
  itself (such as `tokens.txt`), download it and run `sha256sum`. `test_model_catalog` in
  `audio2_sherpa_stt` checks that every model in the catalog has the files its kind needs.

## License

This package's own files and sherpa-onnx are Apache-2.0 (`LICENSE.sherpa-onnx`); ONNX Runtime
is MIT. The models' licenses vary: each is named in `models.txt`, and
`share/sherpa_onnx_vendor/LICENSE.models` says where each model comes from, with its license.
All are open: MIT (Moonshine's English models, Silero), Apache-2.0 (Zipformer) and CC-BY-4.0
(Parakeet, and the LibriSpeech sample recording), which asks that you credit the authors.
