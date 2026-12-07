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

whisper.cpp and its models come from [`whisper_cpp_vendor`](../whisper_cpp_vendor/package.xml).
It builds a pinned release of whisper.cpp, and downloads the `base.en` model (148 MB) and the
Silero VAD model at build time, from pinned Hugging Face revisions with checked hashes.
whisper.cpp, OpenAI's Whisper models and the Silero model are all under the MIT license; their
license texts are installed in `share/whisper_cpp_vendor`.

```bash
colcon build --packages-up-to audio2_whisper_stt
source install/setup.bash
```

Options of `whisper_cpp_vendor`, given with `--cmake-args`:

| Option | Default | Meaning |
|---|---|---|
| `WHISPER_VENDOR_MODELS` | `base.en` | Models to install, separated by semicolons: `tiny.en`, `base.en`, `small.en`, and the multilingual `tiny`, `base`, `small` |
| `WHISPER_VENDOR_NATIVE` | `ON` | Optimize for this computer's CPU. Turn off to build for other computers |
| `WHISPER_VENDOR_CUDA` | `OFF` | Build with CUDA, for `whisper.use_gpu`. Needs the CUDA toolkit |

For example:

```bash
colcon build --packages-select whisper_cpp_vendor --cmake-args -DWHISPER_VENDOR_MODELS="base.en;small.en"
```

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
3. otherwise `base.en`.

The value is either a model name among those installed, or the path of a ggml model file.

The `.en` models know only English. With a multilingual model, `stt_language` chooses the
language. Left empty, whisper detects it for each piece of speech, and reports it in
`SttResult.language`.

## Parameters

Declared on `audio2_stt_node` when the engine starts. All are read-only.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `whisper.model` | string | `""` | Model name or file; see above |
| `whisper.vad_model` | string | `""` | Voice activity detection model name or file; empty for the installed Silero v6.2.0 |
| `whisper.threads` | integer | up to 4 | Threads used to transcribe |
| `whisper.use_gpu` | bool | `false` | Transcribe on the GPU, if whisper.cpp was built for one |
| `whisper.vad_threshold` | double | `0.5` | Probability of speech above which audio is speech. Speech goes on until it falls below 0.15 less |
| `whisper.min_silence_ms` | integer | `500` | Pause that ends a piece of speech. Shorter gives results sooner, but cuts sentences at pauses |
| `whisper.min_speech_ms` | integer | `250` | Shortest speech transcribed |
| `whisper.speech_pad_ms` | integer | `200` | Audio included before and after speech |
| `whisper.max_segment_s` | double | `25.0` | Longest speech transcribed at once; longer speech is transcribed in pieces (whisper takes at most 30 s) |
| `whisper.partial_interval_s` | double | `0.0` | While speech goes on, transcribe it so far this often and publish it as a partial result (`is_final` false). 0 for only final results. Each partial result transcribes all the speech so far, so keep it to a second or more |
| `whisper.no_speech_threshold` | double | `0.6` | Text whisper thinks is not speech, with at least this probability, is dropped |

Whisper's notes for sounds that are not speech, such as `[BLANK_AUDIO]` or `(wind blowing)`, are
dropped too.

whisper.cpp's own log goes to the logger `audio2_whisper_stt.whisper_cpp`, at debug level,
except for its warnings and errors. To see it:

```bash
ros2 run audio2_stream audio2_stt_node --ros-args --log-level audio2_whisper_stt.whisper_cpp:=debug
```

## Tests

`test_whisper_engine` transcribes whisper.cpp's sample recording (`jfk.wav`, installed by
`whisper_cpp_vendor`) with the installed `base.en` model. `test_speech_segmenter` tests the
segmentation without any model.
