# audio2_sherpa_stt

Speech-to-text with [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) for
[`audio2_stt_node`](../audio2_stream/doc/Nodes/audio2_stt_node.md): an engine plugin, provider
`sherpa`. sherpa-onnx runs many kinds of speech recognition model with ONNX Runtime, on the CPU.
This engine runs two kinds:

- **Streaming models**, such as Zipformer, take the audio as it comes, and recognize words as
  they are spoken. The model itself decides where an utterance ends, from the pause after it.
  With `sherpa.partial_interval_s`, the words so far are published as partial results, at no
  extra cost.
- **Offline models**, such as Moonshine and Parakeet, transcribe whole utterances, as Whisper
  does. The [Silero](https://github.com/snakers4/silero-vad) voice activity detector finds the
  speech as audio arrives, and each piece is transcribed once a pause ends it, as one final
  `SttResult`. They are generally more accurate than streaming models of their size.

It also speaks: a text-to-speech engine plugin of
[`audio2_play_node`](../audio2_stream/doc/Nodes/audio2_play_node.md), also provider `sherpa`,
with Kyutai's [Pocket TTS](https://github.com/kyutai-labs/pocket-tts). See
[Speech synthesis](#speech-synthesis).

## Installing

sherpa-onnx comes from [`sherpa_onnx_vendor`](../sherpa_onnx_vendor/README.md), which builds a
pinned release of it with the ONNX Runtime it needs. The models are not part of the build: each
is downloaded the first time it is used, including the default, `moonshine-tiny-en` (44 MB), and
the Silero model (2.3 MB) (see [Where the models are](#where-the-models-are)).

```bash
colcon build --packages-up-to audio2_sherpa_stt
source install/setup.bash
```

## Running

```bash
# The microphone, with echo cancellation, transcribed with Moonshine
ros2 launch audio2 stt.launch.py provider:=sherpa
ros2 topic echo /stt_result

# With the streaming Zipformer, publishing the words so far every 0.2 s
ros2 launch audio2 stt.launch.py provider:=sherpa model:=zipformer-en partial_interval:=0.2
```

## Models

The model is chosen by name, when the engine starts:

1. the `sherpa.model` parameter, if it is set;
2. otherwise the node's `stt_model` parameter, if it is set;
3. otherwise the first model installed with `sherpa_onnx_vendor` (`SHERPA_ONNX_VENDOR_MODELS`),
   if it installed any;
4. otherwise `moonshine-tiny-en`.

The names are those of the catalog that `sherpa_onnx_vendor` installs
([`models.txt.in`](../sherpa_onnx_vendor/models.txt.in)); `ros2 run audio2_sherpa_stt
download_models --list` lists them:

| Name | Kind | Size | Languages | License | |
|---|---|---|---|---|---|
| `moonshine-tiny-en` | offline | 44 MB | English | MIT | [Moonshine](https://github.com/moonshine-ai/moonshine) v2 tiny. The default: small, fast and accurate |
| `moonshine-base-en` | offline | 141 MB | English | MIT | Moonshine v2 base: more accurate, and slower |
| `moonshine-v1-tiny-en` | offline | 124 MB | English | MIT | Moonshine v1 tiny |
| `zipformer-en` | streaming | 73 MB | English | Apache-2.0 | Streaming [Zipformer](https://github.com/k2-fsa/icefall) transducer, trained on LibriSpeech |
| `zipformer-en-20m` | streaming | 46 MB | English | Apache-2.0 | A smaller streaming Zipformer, for slower computers. It sometimes misses the first words after a pause, depending on just where they start |
| `parakeet-tdt-v2-en` | offline | 661 MB | English | CC-BY-4.0 | NVIDIA [Parakeet TDT 0.6B v2](https://huggingface.co/nvidia/parakeet-tdt-0.6b-v2): very accurate, with punctuation |
| `parakeet-tdt-v3` | offline | 670 MB | 25 European languages | CC-BY-4.0 | NVIDIA [Parakeet TDT 0.6B v3](https://huggingface.co/nvidia/parakeet-tdt-0.6b-v3), which finds the language itself |

Moonshine and Parakeet give text with capitals and punctuation. The Zipformer models, trained
on LibriSpeech, give capitals only, without punctuation: `AFTER EARLY NIGHTFALL THE YELLOW
LAMPS`.

How quickly each transcribes, and what it heard, from the tests: 9.1 seconds of audio (a second
of silence, the 6.6-second LibriSpeech recording "After early nightfall the yellow lamps would
light up here and there the squalid quarter of the brothels", and 1.5 s of silence), fed as
fast as it is taken, on a laptop's CPU (Intel i9-12900H), with 2 threads:

| Model | Time | Heard |
|---|---|---|
| `moonshine-tiny-en` | 0.17 s | After early nightfall, the yellow lamps would light up here and there the squalid quarter of the brothels. |
| `moonshine-base-en` | 0.27 s | the same |
| `moonshine-v1-tiny-en` | 0.15 s | the same |
| `zipformer-en` | 0.43 s | AFTER EARLY NIGHTFALL THE YELLOW LAMPS WOULD LIGHT UP HERE AND THERE THE SQUALID QUARTER OF THE BROTHELS |
| `zipformer-en-20m` | 0.20 s | ... THE SQUALID QUARTER OF THE BROFFELS |
| `parakeet-tdt-v2-en` | 0.52 s | After early nightfall the yellow lamps would light up here and there the squalid quarter of the brothels, |
| `parakeet-tdt-v3` | 0.60 s | After early nightfall the yellow lamps would light up here and there the squalid quarter of the brothels. |

All are much faster than real time. Streamed in real time through `audio2_stt_node`, with 4
threads, the recording took 0.5 s of CPU time with `moonshine-tiny-en`, and 0.7 s with
`zipformer-en` publishing partial results (see [CPU use](#cpu-use)).

From a microphone, an offline model's result comes after the pause that ends the speech
(`sherpa.min_silence_ms`, 0.5 s), plus the time to transcribe it. A streaming model's final
result comes `sherpa.endpoint_silence_ms` (0.8 s) after the last word, and its partial results
as the words are spoken.

`stt_language` is only checked: a model that knows a list of languages refuses to start a
session for another. `SttResult.language` is the model's language when it knows only one.

### Models of your own

sherpa-onnx runs [many more models](https://k2-fsa.github.io/sherpa/onnx/pretrained_models/index.html)
than the catalog names. To use one, describe it in a catalog of your own, in the format of
`models.txt.in`, and give it with `sherpa.models_file`. Its models are added to the others, and
replace any of the same name. The files can be in a folder (`dir`), or downloaded (`url`, with
each file's SHA256 and size):

```text
model sense-voice offline-sense-voice
  about SenseVoice, Chinese, English, Japanese, Korean and Cantonese
  dir /opt/models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17
  file model model.int8.onnx
  file tokens tokens.txt
  language zh en ja ko yue
```

A `bpe_vocab PATH` line (relative to the catalog unless absolute) names a model's SentencePiece
vocabulary, which [hotwords](#hotwords) need.

```bash
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=sherpa \
  -p sherpa.models_file:=/opt/models/my_models.txt -p sherpa.model:=sense-voice
```

The kinds, and the files (`ROLE`s) each needs, are listed at the top of `models.txt.in`:
streaming transducers, Zipformer2 CTC and Paraformer models, and offline Moonshine, transducer,
NeMo transducer and CTC, Whisper, SenseVoice and Paraformer models. Those the catalog names
(streaming transducer, Moonshine and NeMo transducer) are tested here; the others are set up as
sherpa-onnx's examples set them up, and have not been.

### Where the models are

For a model named in the catalog, the engine looks for each of its files:

1. among the models installed with `sherpa_onnx_vendor` (with `SHERPA_ONNX_VENDOR_MODELS`), in
   `install/sherpa_onnx_vendor/share/sherpa_onnx_vendor/models/NAME`;
2. then among those it has downloaded, in `.cache/sherpa_onnx/NAME` in the node's working
   directory (the `sherpa.cache_dir` parameter), as the whisper models are in
   `.cache/whisper_cpp`;
3. then, if `sherpa.download` is true, downloads it into that folder.

Each download comes from the pinned revision the catalog gives, and is checked against the
SHA256 and size the catalog gives for it. It goes to a temporary file, renamed only once it is
right, so a failed or interrupted download leaves nothing behind. A file found with the wrong
size is downloaded again. Progress is logged every 10 seconds, and shutting down the node stops
it. The node starts transcribing once it has its models; audio that arrives meanwhile waits,
up to 60 seconds of it.

#### Without the network

For a robot that must not download while it runs, download the models ahead of time, from the
folder the node will run in, and turn downloads off:

```bash
ros2 run audio2_sherpa_stt download_models                 # the default model and Silero
ros2 run audio2_sherpa_stt download_models zipformer-en    # others, by name
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=sherpa \
  -p stt_model:=zipformer-en -p sherpa.download:=false
```

`download_models --cache-dir DIR` downloads into another folder, for `sherpa.cache_dir`, and
`--models-file FILE` adds a catalog of your own. Streaming models need no voice activity
detector; offline models need `silero-vad` too.

## Parameters

Declared on `audio2_stt_node` when the engine starts. All are read-only.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `sherpa.model` | string | `""` | Model name; see [Models](#models) |
| `sherpa.models_file` | string | `""` | A catalog of your own, whose models are added; see [Models of your own](#models-of-your-own) |
| `sherpa.vad_model` | string | `"silero-vad"` | Voice activity detection model, for offline models |
| `sherpa.download` | bool | `true` | Download a model that is not installed, the first time it is used |
| `sherpa.cache_dir` | string | `".cache/sherpa_onnx"` | Folder of downloaded models; relative to the node's working directory, unless absolute |
| `sherpa.threads` | integer | up to 4 | Threads used to recognize speech |
| `sherpa.provider` | string | `"cpu"` | ONNX Runtime execution provider: `cpu`, or `cuda` if `sherpa_onnx_vendor` was built with `SHERPA_ONNX_VENDOR_GPU`. With `PROVIDER:FILE`, ONNX Runtime's options come from FILE rather than the engine's; see [CPU use](#cpu-use) |
| `sherpa.decoding_method` | string | `"greedy_search"` | `greedy_search`, or `modified_beam_search` for transducers: a little more accurate, and slower |
| `sherpa.partial_interval_s` | double | `0.0` | While speech goes on, publish the words so far this often, as a partial result (`is_final` false). 0 for only final results. For streaming models this costs nothing more, and a result is published only when the words change. For offline models, each partial result transcribes all the speech so far |
| `sherpa.vad_threshold` | double | `0.5` | Offline models: probability of speech above which audio is speech |
| `sherpa.min_silence_ms` | integer | `500` | Offline models: pause that ends a piece of speech. Shorter gives results sooner, but cuts sentences at pauses |
| `sherpa.min_speech_ms` | integer | `250` | Offline models: shortest speech transcribed |
| `sherpa.max_segment_s` | double | `20.0` | Offline models: speech longer than this is split at the next short pause |
| `sherpa.endpoint_silence_ms` | integer | `800` | Streaming models: pause after speech that ends an utterance |
| `sherpa.max_utterance_s` | double | `20.0` | Streaming models: an utterance this long is ended |
| `sherpa.hotwords` | string array | `[]` | Phrases recognition is biased towards, each optionally followed by ` :SCORE`; see [Hotwords](#hotwords). Streaming transducers (`zipformer-en`, `zipformer-en-20m`) only |
| `sherpa.hotwords_file` | string | `""` | A file of more hotwords, a phrase a line; blank lines and lines starting with `#` are skipped |
| `sherpa.hotwords_score` | double | `1.5` | How much hotwords are boosted, unless a phrase gives its own score |

Times: an offline model's results start a little before the speech (up to 0.35 s: the voice
activity detector keeps some audio from before it was sure of speech) and end where it ends. A
streaming model's start when its first word was recognized.

sherpa-onnx writes its own errors, such as a model that cannot be loaded, to standard error.

### Hotwords

Hotwords bias recognition towards phrases you expect: the robot's name, people's names,
commands. For example, `zipformer-en-20m` hears the end of the test recording as "the squalid
quarter of the broffels", and with `brothels` as a hotword, as "brothels":

```bash
ros2 run audio2_stream audio2_stt_node --ros-args -p stt_default_provider:=sherpa \
  -p sherpa.model:=zipformer-en -p sherpa.hotwords:="['hey robot', 'kent james :2.5']"
```

- Only streaming transducer models (`zipformer-en`, `zipformer-en-20m`) take hotwords. Others
  fail to load with them set, rather than ignoring them.
- They decode with `modified_beam_search` (sherpa-onnx uses hotwords only there), whatever
  `sherpa.decoding_method` says: a little slower than greedy search.
- sherpa-onnx splits each word into the model's tokens with the model's SentencePiece
  vocabulary, its `bpe_vocab` in the catalog. `sherpa_onnx_vendor` installs the one both
  Zipformers use. A model of your own needs a `bpe_vocab` line naming one: make it from the
  model's `bpe.model` with sherpa-onnx's `scripts/export_bpe_vocab.py`.
- The Zipformers know only upper case, so hotwords are put in upper case for them (for any model
  whose tokens have no lower case letters). If the vocabulary splits a word into a token the
  model does not have, that token is left out of the phrase, and sherpa-onnx says so on standard
  error.
- A phrase's boost is `sherpa.hotwords_score` (1.5), or its own `:SCORE`. Too high, and the
  model hears hotwords that were not said.

### CPU use

ONNX Runtime's threads busy-wait for work by default. A streaming model is given audio every few
tens of milliseconds, so its threads would never rest: with 4 threads, `zipformer-en` used 55 s
of CPU time to transcribe 8 s of audio streamed in real time. So the engine gives sherpa-onnx
the provider as `cpu:FILE`, where FILE is the package's
[`config/onnxruntime.config`](config/onnxruntime.config), which tells ONNX Runtime's threads to
sleep when they wait: the same audio then took 0.6 s of CPU time. A `sherpa.provider` that names
a file of its own (`cuda:/path/to/options.config`) is passed as it is; copy the two
`SessionConfig` lines into that file to keep them. The format is
[sherpa-onnx's](https://github.com/k2-fsa/sherpa-onnx/blob/v2.0.3/sherpa-onnx/csrc/session.cc).

## Speech synthesis

The text-to-speech engine `sherpa` speaks with `pocket-tts-en`, Kyutai's
[Pocket TTS](https://huggingface.co/kyutai/pocket-tts) (English, 200 MB), which reads plain
text: no phonemizer, so no GPL code. It speaks like a recording it is given, a few seconds of
someone talking. The voice of a request is one of the model's voices, or the path of a WAV file
(mono) of your own:

| Voice | Recording |
|-------|-----------|
| `alba` (the default) | Voice-acted by Alba MacKenna (CC-BY-4.0) |
| `marius` | A volunteer of Kyutai's Unmute Voice Donation Project (CC0) |
| `javert` | Likewise (CC0) |

They are the recordings Pocket TTS itself uses for these names, from
[kyutai/tts-voices](https://huggingface.co/kyutai/tts-voices). Kyutai's terms prohibit cloning
a voice without its owner's explicit and lawful consent, and presenting generated speech as a
real person's: use recordings of your own voice, or of people who have agreed.

```bash
ros2 run audio2_stream audio2_play_node
ros2 topic pub --once /tts_request audio2_stream_msgs/msg/TtsRequest \
  "{text: 'Hello from Pocket TTS.', provider: {name: 'sherpa', voice: 'marius'}}"
```

The model and its voices are downloaded the first time the engine is used, as the speech
recognition models are (`ros2 run audio2_sherpa_stt download_models pocket-tts-en` downloads
them ahead of time), or installed with `-DSHERPA_ONNX_VENDOR_MODELS=pocket-tts-en`. With two
threads of a desktop computer, speech comes 2 to 3 times faster than it plays, the first of it after
1 to 2 seconds; it plays as it is made. Requests are spoken one at a time. A recording is read
the first time its voice is used, and kept; a quiet one is made louder first, since the model
speaks about as loudly as its recording.

Declared on `audio2_play_node` when the engine starts. All are read-only.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `sherpa.model` | string | `"pocket-tts-en"` | Speech synthesis model, from the catalog. A request naming another model is an error |
| `sherpa.voice` | string | `""` | Voice of requests that name none: one of the model's voices, or the path of a WAV file. Empty for the model's first voice |
| `sherpa.models_file` | string | `""` | A catalog of your own, whose models are added |
| `sherpa.download` | bool | `true` | Download the model and its voices if not installed, the first time they are used |
| `sherpa.cache_dir` | string | `".cache/sherpa_onnx"` | Folder of downloaded models |
| `sherpa.threads` | integer | up to 2 | Threads used to synthesize speech; more did not make it faster |
| `sherpa.provider` | string | `"cpu"` | ONNX Runtime execution provider, as for speech recognition |
| `sherpa.steps` | integer | `5` | Flow-matching steps for each piece of audio: more is slower, and may sound better |

## Tests

`test_sherpa_engine` transcribes a LibriSpeech recording, installed by `sherpa_onnx_vendor`, with
each model of the catalog that `sherpa_onnx_vendor` installed: one utterance, two, silence,
partial results, and stopping. The tests of models that are not installed are skipped, saying
so: tests download nothing. To run them all:

```bash
colcon build --packages-select sherpa_onnx_vendor --cmake-args \
  "-DSHERPA_ONNX_VENDOR_MODELS=moonshine-tiny-en;moonshine-base-en;moonshine-v1-tiny-en;zipformer-en;zipformer-en-20m;parakeet-tdt-v2-en;parakeet-tdt-v3"
colcon test --packages-select audio2_sherpa_stt
```

`test_sherpa_tts_engine` speaks with `pocket-tts-en` and its voices, if `sherpa_onnx_vendor`
installed it (add `pocket-tts-en` to the models above), and is skipped otherwise.

`test_model_catalog` tests the catalog, and finding models and downloading them, from a local
HTTP server rather than the network.

## License

Apache-2.0. sherpa-onnx is Apache-2.0, and ONNX Runtime MIT; sherpa-onnx is built without its
phonemizers, so there is no GPL code. Each model has its own license,
given above and in the catalog; see [`sherpa_onnx_vendor`](../sherpa_onnx_vendor/README.md#license).
