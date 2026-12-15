# audio2_whisper_stt

Speech-to-text with [whisper.cpp](https://github.com/ggml-org/whisper.cpp) for
[`audio2_stt_node`](../audio2_stream/doc/Nodes/audio2_stt_node.md): an engine plugin, provider
`whisper`, which is the node's default.

Whisper transcribes whole utterances rather than a live stream. So the engine listens with the
[Silero](https://github.com/snakers4/silero-vad) voice activity detector, run by whisper.cpp,
as audio arrives, and transcribes each piece of speech once a pause ends it. Each piece is
published as one final `SttResult`, typically a phrase or sentence. It runs on the CPU: with
`base.en`, the 11-second sample recording takes about 3 seconds to transcribe on a laptop.

## Installing

whisper.cpp comes from [`whisper_cpp_vendor`](../whisper_cpp_vendor/README.md), which builds a
pinned release of it. The models are not part of the build: each is downloaded the first time
it is used, including the default `base.en` (148 MB) and the Silero voice activity detection
model (0.9 MB) (see [Where the models are](#where-the-models-are)). whisper.cpp, OpenAI's
Whisper models and the Silero model are all under the MIT license; their license texts are
installed in `share/whisper_cpp_vendor`.

```bash
colcon build --packages-up-to audio2_whisper_stt
source install/setup.bash
```

Options of `whisper_cpp_vendor`, given with `--cmake-args`:

| Option | Default | Meaning |
|---|---|---|
| `WHISPER_VENDOR_INSTALL_MODELS` | `OFF` | Download a Whisper model and the Silero model at build time, check their hashes, and install them. Needed for the transcription tests, which download nothing |
| `WHISPER_VENDOR_MODEL` | `base.en` | The Whisper model `WHISPER_VENDOR_INSTALL_MODELS` installs, such as `small.en`. It is then the default model |
| `WHISPER_VENDOR_NATIVE` | `ON` | Optimize for this computer's CPU. Turn off to build for other computers |
| `WHISPER_VENDOR_CUDA` | `OFF` | Build with CUDA, for `whisper.use_gpu`. Needs the CUDA toolkit |

### Smaller and larger models

`base.en` is a middle size. A smaller model is faster and less accurate; a larger one, slower
and more accurate. Choose one by name when the node starts:

```bash
ros2 launch audio2 stt.launch.py model:=tiny.en
ros2 launch audio2 stt.launch.py model:=small.en
```

The models are the files `ggml-NAME.bin` listed at
[whisper.cpp's Hugging Face repository](https://huggingface.co/ggerganov/whisper.cpp/tree/5359861c739e955e79d9a303bcbc70fb988958b1),
at the revision `whisper_cpp_vendor` pins. Among them:

| Size | English only | Multilingual | File |
|---|---|---|---|
| tiny | `tiny.en` | `tiny` | 78 MB |
| base | `base.en` (default) | `base` | 148 MB |
| small | `small.en` | `small` | 488 MB |
| medium | `medium.en` | `medium` | 1.5 GB |
| large | | `large-v3` | 3.1 GB |
| large turbo | | `large-v3-turbo`: nearly as accurate as `large-v3`, and much faster | 1.6 GB |

Most also come quantized, smaller and faster and a little less accurate, such as
`small.en-q5_1` (190 MB) or `large-v3-turbo-q5_0` (574 MB). OpenAI's
[table of the models](https://github.com/openai/whisper#available-models-and-languages)
compares their sizes, memory and speed.

How quickly some transcribe, streaming the 11-second sample recording (`jfk.wav`) in real
time on a laptop. "Behind" is how long after the end of the recording its last words were
published; all four were correct:

| Model | Device | Behind |
|---|---|---|
| `tiny.en` | CPU | 0.4 s |
| `base.en` | CPU | 0.7 s |
| `small.en` | CPU | 3 s |
| `small.en` | GPU (RTX 3070 Ti Laptop) | 0.1 s |

### CUDA

whisper.cpp can transcribe on an NVIDIA GPU. That needs the CUDA toolkit (with `nvcc` on the `PATH`)
when `whisper_cpp_vendor` is built, and an NVIDIA driver when it runs:

```bash
colcon build --packages-select whisper_cpp_vendor --cmake-args -DWHISPER_VENDOR_CUDA=ON
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_model:=small.en -p whisper.use_gpu:=true
```

`whisper.use_gpu` is false by default, so a CUDA build still transcribes on the CPU until it is
set. With `--log-level audio2_whisper_stt.whisper_cpp:=debug`, whisper.cpp logs `using CUDA0
backend` when it uses the GPU. The build takes several minutes longer, compiling whisper.cpp's
CUDA kernels. The installed libraries look for the CUDA libraries where the toolkit was, so the
toolkit need not be on the loader's path.

On a computer with more than one GPU, `whisper.gpu_device` chooses one (0 is the first).

In a docker container, the GPU needs `--gpus all` (and the NVIDIA container toolkit on the
host), and the image needs the CUDA toolkit to build.

### Changing the options

Options are kept in the package's CMake cache (`build/whisper_cpp_vendor/CMakeCache.txt`): a
later plain `colcon build` keeps them. Change one by giving it again, or add
`--cmake-clean-cache` to go back to the defaults. Changing them reconfigures whisper.cpp in a
few seconds; turning CUDA on recompiles it. Turning `WHISPER_VENDOR_INSTALL_MODELS` off, or
changing `WHISPER_VENDOR_MODEL`, does not remove models already installed, though the default
follows the change: to remove them, delete `install/whisper_cpp_vendor` and build again.

`--cmake-args` goes to every package being built, so give it with `--packages-select
whisper_cpp_vendor`, or other packages warn that they do not use it. To give the options on
every build, put them in a `colcon.meta` file where you run `colcon build`:

```json
{
  "names": {
    "whisper_cpp_vendor": {
      "cmake-args": ["-DWHISPER_VENDOR_CUDA=ON", "-DWHISPER_VENDOR_INSTALL_MODELS=ON",
                     "-DWHISPER_VENDOR_MODEL=small.en"]
    }
  }
}
```

### Where the models are

The engine looks for a model named, say, `small.en` (the file `ggml-small.en.bin`):

1. among the models installed with `whisper_cpp_vendor` (with
   `WHISPER_VENDOR_INSTALL_MODELS`), in `install/whisper_cpp_vendor/share/whisper_cpp_vendor/models`;
2. then among those it has downloaded, in `.cache/whisper_cpp` in the node's working directory
   (the `whisper.cache_dir` parameter), as the piper voices are in `.cache/piper_tts`;
3. then, if `whisper.download` is true, downloads it into that folder.

Downloads come from the Hugging Face revisions that `whisper_cpp_vendor` pins (its installed
`model_sources.txt`). Hugging Face reports each file's SHA256 and size at that revision, and the
download is checked against them. It goes to a temporary file, renamed only once it is right, so
a failed or interrupted download leaves nothing behind. Progress is logged every 10 seconds,
and shutting down the node stops it. The node starts transcribing once it has its models;
audio that arrives meanwhile waits, up to 60 seconds of it. Downloaded models can be deleted
from the cache folder at any time.

#### Without the network

For a robot that must not download while it runs, download the models ahead of time, from the
folder the node will run in, and turn downloads off:

```bash
ros2 run audio2_whisper_stt download_models            # the default model and Silero
ros2 run audio2_whisper_stt download_models small.en   # others, by name
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_model:=small.en -p whisper.download:=false
```

`download_models --cache-dir DIR` downloads into another folder, for `whisper.cache_dir`. With
`whisper.download` false, a model that is not there is an error, which names the models that
are.

## Running

```bash
# The microphone, with echo cancellation, transcribed
ros2 launch audio2 stt.launch.py
ros2 topic echo /stt_result

# A larger model
ros2 launch audio2 stt.launch.py model:=small.en
```

## Models and languages

The model is chosen when the engine starts:

1. the `whisper.model` parameter, if it is set;
2. otherwise the node's `stt_model` parameter, if it is set;
3. otherwise the model installed with `whisper_cpp_vendor` (`WHISPER_VENDOR_MODEL`), if it
   installed one;
4. otherwise `base.en`.

The value is either a model name (see [Models](#smaller-and-larger-models)), or the path of a
ggml model file: one with a `/` in it, or ending in `.bin`.

The `.en` models know only English. With a multilingual model, `stt_language` chooses the
language. Left empty, whisper detects it for each piece of speech, and reports it in
`SttResult.language`.

## Parameters

Declared on `audio2_stt_node` when the engine starts. All are read-only.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `whisper.model` | string | `""` | Model name or file; see above |
| `whisper.vad_model` | string | `""` | Voice activity detection model name or file; empty for Silero v6.2.0 |
| `whisper.download` | bool | `true` | Download a model that is not installed, the first time it is used |
| `whisper.cache_dir` | string | `".cache/whisper_cpp"` | Folder of downloaded models; relative to the node's working directory, unless absolute |
| `whisper.threads` | integer | up to 4 | Threads used to transcribe |
| `whisper.use_gpu` | bool | `false` | Transcribe on the GPU, if whisper.cpp was built for one |
| `whisper.gpu_device` | integer | `0` | Which GPU to use, with `use_gpu`, counting from 0 |
| `whisper.flash_attn` | bool | `true` | Use flash attention, which is usually faster |
| `whisper.vad_threshold` | double | `0.5` | Probability of speech above which audio is speech. Speech goes on until it falls below 0.15 less |
| `whisper.min_silence_ms` | integer | `500` | Pause that ends a piece of speech. Shorter gives results sooner, but cuts sentences at pauses |
| `whisper.min_speech_ms` | integer | `250` | Shortest speech transcribed |
| `whisper.speech_pad_ms` | integer | `200` | Audio included before and after speech |
| `whisper.max_segment_s` | double | `25.0` | Longest speech transcribed at once; longer speech is transcribed in pieces (whisper takes at most 30 s) |
| `whisper.partial_interval_s` | double | `0.0` | While speech goes on, transcribe it so far this often and publish it as a partial result (`is_final` false). 0 for only final results. Each partial result transcribes all the speech so far, so keep it to a second or more |
| `whisper.no_speech_threshold` | double | `0.6` | Text whisper thinks is not speech, with at least this probability, is dropped |

The node's `stt_prompt` parameter, which can be changed while the node runs, is whisper's
`initial_prompt` for the next piece of speech (see
[Prompts](../audio2_stream/doc/Nodes/audio2_stt_node.md#prompts)).

Whisper's notes for sounds that are not speech, such as `[BLANK_AUDIO]` or `(wind blowing)`, are
dropped too.

whisper.cpp's own log goes to the logger `audio2_whisper_stt.whisper_cpp`, at debug level,
except for its warnings and errors. To see it:

```bash
ros2 run audio2_stream audio2_stt_node --ros-args --log-level audio2_whisper_stt.whisper_cpp:=debug
```

## The Silero voice activity detector

The package also provides the Silero detector to other engines, as the voice activity detector
plugin `silero` (see [stt_engine.md](../audio2_stream/doc/stt_engine.md#finding-utterances)).
The [HTTP providers](../audio2_stream/doc/Nodes/audio2_stt_node.md#http-providers) of
`audio2_stt_node` use it when this package is installed. Each stream has its own copy of the
model, so streams are detected at once. Its parameters, declared when an engine first uses it:

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `silero.model` | string | `""` | Silero model name or file; empty for Silero v6.2.0 |
| `silero.download` | bool | `true` | Download the model if it is not installed, the first time it is used |
| `silero.cache_dir` | string | `".cache/whisper_cpp"` | Folder of downloaded models, as for `whisper.cache_dir` |

## Tests

`test_whisper_engine` transcribes whisper.cpp's sample recording (`jfk.wav`, installed by
`whisper_cpp_vendor`) with the model `whisper_cpp_vendor` installed. It runs only if it was built
with `WHISPER_VENDOR_INSTALL_MODELS`, and otherwise is skipped, saying so: tests download nothing.
It also tests the `silero` detector, if the Silero model is installed. The segmentation
(`SpeechSegmenter.hpp`, shared with other engines) is tested in `audio2_stream`.
`test_model_store` tests finding models and downloading them, from a local HTTP server that
answers as Hugging Face does, rather than the network.
