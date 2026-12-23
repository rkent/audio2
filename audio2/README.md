# audio2

Metapackage for the audio2 repository. It depends on every package in the repository, and on
[alsa_gain](https://github.com/rkent/alsa_gain), so one name builds or installs them all, and it
installs launch files that demonstrate them.

## Building

From the root of your workspace, with audio2 in `src/audio2`, first clone the repositories audio2
needs besides itself (alsa_gain), then build:

```bash
vcs import src < src/audio2/audio2.repos
colcon build --packages-up-to audio2
source install/setup.bash
```

This builds every package, including all text-to-speech engines, and whisper.cpp and sherpa-onnx
for speech-to-text (whose models are downloaded when first used, into `.cache/whisper_cpp` and
`.cache/sherpa_onnx`). Some of them need separately installed pip
packages (each package's `pip_requirements.txt`) and downloaded voices or models. Downloaded voices
are typically automatically downloaded the first time they are needed, and cached for future use in a .cache
directory in the workspace.

## Demos

Each demo starts the nodes it needs and sends them requests with `ros2 topic pub`, so you can
copy the requests into your own scripts. Run one with, for example:

```bash
ros2 launch audio2 play_file.launch.py
```

To list a demo's arguments, add `--show-args`. Every demo that plays sound takes `device_name`,
the playback device (`default` for the system default).

| Launch file | Demonstrates | Needs |
|---|---|---|
| `play_file.launch.py` | Playing a sound file. Arguments: `file`, `handle`, `play_type` (0 once, 1 loop until stopped, 2 stop) | |
| `loop_file.launch.py` | Playing a sound file in a loop, then stopping it. Arguments: `file` (default an engine rumble, `spaceEngineLow_002.ogg`), `duration` (seconds, default 10) | |
| `stream_handling.launch.py` | What happens when a sound arrives while others play: mix, mute, queue, ignore and cancel, with a log line for each saying what to listen for | |
| `remote_stream.launch.py` | Streaming a sound file over a ROS topic with `audio2_play_remote_node`, for another node (possibly on another machine) to play. Argument: `file` | |
| `capture_loopback.launch.py` | Capturing a microphone with `audio2_capture_node` and playing it over a topic. Use headphones. Arguments: `capture_device`, `channels` | A microphone |
| `echo_test.launch.py` | Echo cancellation: `audio2_node` loops a laser sound as noise, which it cancels, while a second play node speaks a phrase, which it should keep. The microphone after and before cancellation, and the echo reference, are recorded from the one take to three files in `echo_test_recordings/` (see [Checking echo cancellation](../audio2_stream/doc/Nodes/audio2_node.md#checking-echo-cancellation)). Arguments: `phrase`, `provider`, `voice` (default piper's `en_US-joe-medium`), `noise_file`, `settle` (seconds of noise before the phrase, default 5), `record_dir`, `capture_device`, `echo_tail_ms`, `echo_delay_ms` | Speakers the microphone can hear, `audio2_piper_tts` with its voice, and a playback device that mixes two programs (`default` does) |
| `tts.launch.py` | Speaking text. Arguments: `text`, `provider` (empty for the default, `flite`), `voice` | The provider's package, and its voice or model |
| `tts_compare.launch.py` | The same sentence spoken by each provider in turn. Arguments: `providers` (comma-separated, default `espeak,piper,voca`; add `tone` for its test beeps), `text` | Providers not installed are skipped, with an error from `audio2_play_node` |
| `tts_remote.launch.py` | Speaking text on one node and playing it on another: `audio2_tts_node` speaks the request and streams the speech over a ROS topic, which `audio2_play_node` plays. Run the two on different machines to synthesize on one and play on another, or run several play nodes to speak on all of them. Arguments: `text`, `provider` (default `flite`), `voice` | The provider's package, and its voice or model |
| `tts_server.launch.py` | Text-to-speech from an HTTP server, through `audio2_stream`'s `<engine>-http` template. Arguments: `engine` (`piper`, `espeak` or `voca`), `text`, `voice`, `request_delay` | The engine's package, and its voice or model |
| `stt.launch.py` | Speech-to-text of the microphone: `audio2_node` captures it with echo cancellation, and `audio2_stt_node` transcribes it, logging what it hears and publishing it on `stt_result`. Arguments: `provider` (default `whisper`; `sherpa` for sherpa-onnx; an HTTP provider such as `openai`; `level` reports bursts of sound), `model` (such as `small.en` for whisper, or `zipformer-en` for sherpa), `language`, `partial_interval` (seconds between partial results of speech still going on, such as `0.2`), `capture_device`, `device_name`, `echo_cancel` | A microphone, and `audio2_whisper_stt` (or `audio2_sherpa_stt` for `sherpa`) |
| `stt_whisper_server.launch.py` | As `stt.launch.py`, through an HTTP transcription server: starts whisper.cpp's `whisper-server` on `127.0.0.1:8080` (downloading its model into `.cache/whisper_cpp` if need be), and once it listens, `audio2_node` and `audio2_stt_node` with the `whisper_server` provider, which sends each utterance to the server. Arguments: `model` (default `base.en`), `threads`, `cache_dir`, `language`, `partial_interval`, `capture_device`, `device_name`, `echo_cancel` | A microphone, `whisper_cpp_vendor` and `audio2_whisper_stt`; port 8080 free |
| `stt_wlk.launch.py` | As `stt_whisper_server.launch.py`, with WhisperLiveKit's server: starts `audio2_wlk_stt`'s `wlk_stt_server` on `127.0.0.1:8000` (downloading its model into `.cache/whisperlivekit` if need be), and once it listens, `audio2_node` and `audio2_stt_node` with the `wlk` provider. Arguments: `model` (default `base`), `backend`, `device` (`cpu`, or `auto` for a GPU), `cache_dir`, `language`, `partial_interval`, `capture_device`, `device_name`, `echo_cancel` | A microphone, and `audio2_wlk_stt` with WhisperLiveKit (Python 3.11 to 3.13); port 8000 free |
| `alsa_gain.launch.py` | Reporting an ALSA mixer control's gain and mute state once with `alsa_gain_node`, after optionally setting them, then exiting. Arguments: `control` (default `auto`, the main volume control), `device`, `percent` (empty to leave the gain alone), `muted` (`true` or `false`; empty to leave it alone), `publish_period` | Linux |

The demos with no needs listed use only `audio2_stream` and the sounds in `audio2_samples`.

Text in the `text` arguments must not contain single quotes, which end the `ros2 topic pub`
message.

## Guides

- [Audio on Linux](doc/linux_audio.md): ALSA directly or through PulseAudio or PipeWire, the sample
  ALSA configuration [samples/99-ros.conf](samples/99-ros.conf), and the basic ALSA tools
- [Audio in a Docker container](doc/docker_audio.md): running audio2 nodes in a container, with
  either setup
- [ALSA configuration](doc/alsa_config.md): mixer controls made by `softvol`, and replacing them
