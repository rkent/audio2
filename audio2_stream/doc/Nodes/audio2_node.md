# audio2_node

## Description

Runs [`audio2_play_node`](audio2_play_node.md) and [`audio2_capture_node`](audio2_capture_node.md) in one process, and removes the sound the play node makes from the captured audio (acoustic echo cancellation, with [SpeexDSP](https://www.speex.org/)). Use it when the microphone can hear the speakers, for example to listen for speech while the robot is talking.

The two nodes keep their names, topics and parameters, with these differences:

- The capture node's `echo_cancel` parameter is `true` by default.

Only sound played by this node is cancelled. Sound from other programs on the computer is not.

## How it works

Each playback stream also adds the audio it writes to the device into a shared *echo reference*. The audio is converted to mono at the capture sample rate and stamped with the time it will be heard. On Linux that time comes from the ALSA device's reported delay. Several streams playing at once are summed, as the device mixes them.

For each chunk read from the microphone, the capture node takes the reference for the time the chunk was recorded. It gives both to SpeexDSP's echo canceller, which adapts a filter modelling the path from speaker to microphone (`echo_tail_ms` long) and subtracts its estimate of the echo. A residual echo suppressor follows, with optional noise suppression (`noise_suppress`).

Cancellation needs the reference no later than the echo. Reference audio stamped somewhat early only uses up some of the filter's length. Reference audio stamped late cannot be cancelled. So when a backend cannot report its delay (WASAPI and Core Audio, for now), audio is stamped when it is written, which is early.

The canceller takes a few seconds to adapt after it starts, and again after the speaker or microphone moves.

## Services

| Service | Service Type | Description |
|---------|--------------|-------------|
| `audio2_play_node/shutdown`, `audio2_capture_node/shutdown` | `std_srvs/srv/Empty` | Either one stops the process, with the same cleanup as Ctrl-C |
| `audio2_capture_node/start_capture`, `audio2_capture_node/stop_capture` | `std_srvs/srv/Trigger` | Start and stop capturing; see [audio2_capture_node.md](audio2_capture_node.md#services) |

A launch file that ends on its own can call `~/shutdown` before its `Shutdown` action: launch stops nodes with SIGINT, which Windows does not support, so there it kills them instead, skipping their cleanup (see `echo_test.launch.py` in the audio2 package).

## Parameters

The play node's parameters are listed in [audio2_play_node.md](audio2_play_node.md) and the capture node's in [audio2_capture_node.md](audio2_capture_node.md). Since both nodes have parameters named `device_name`, `stream_queue_frames`, `device_period_ms`, `device_buffer_periods` and `log_frames`, set them per node: with a parameter file that has a section for each node, as [`launch/play_capture.launch.py`](../../launch/play_capture.launch.py) does, or as `-p` overrides only where both nodes should get the value.

The capture node's echo cancellation parameters:

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `echo_cancel` | bool | `true` | Cancel the echo of the audio this node plays |
| `echo_tail_ms` | integer | `200` | Length of the echo to cancel, in milliseconds: the room's reverberation plus any error in the reference's timing. Longer adapts more slowly and uses more CPU |
| `echo_delay_ms` | double | `0.0` | How much later than its timestamp the reference is heard, beyond the device's reported delay. A positive value frees filter length when audio is stamped early. It must not exceed the real delay, or the echo cannot be cancelled. Use a negative value if the reference arrives late |
| `noise_suppress` | bool | `false` | Also suppress stationary noise (fans, hum) |
| `raw_audio_topic` | string | `""` | Also publish the microphone before echo cancellation on this topic, empty for none. It is delayed as much as the cancelled audio (10 ms), so the two stay aligned sample for sample |
| `reference_audio_topic` | string | `""` | Also publish the echo reference, as given to the canceller with each chunk, on this topic, aligned with the other two. For checking the reference's timing; empty for none |

## Launch

```bash
ros2 launch audio2_stream play_capture.launch.py
# A particular microphone, without echo cancellation, for comparison
ros2 launch audio2_stream play_capture.launch.py capture_device:=plughw:CARD=PCH,DEV=0 echo_cancel:=false
```

| Launch argument | Default | Meaning |
|---|---|---|
| `device_name` | `default` | Playback device |
| `capture_device` | `default` | Capture device |
| `channels` | `1` | Channels to capture |
| `samplerate` | `48000` | Capture sample rate, also the echo canceller's rate |
| `audio_topic` | `capture_audio_chunks` | Topic for the captured audio |
| `echo_cancel`, `echo_tail_ms`, `echo_delay_ms`, `noise_suppress` | see above | Echo cancellation |
| `raw_audio_topic` | empty | Topic for the microphone before echo cancellation; `raw_audio_chunks` when `record` is true |
| `reference_audio_topic` | empty | Topic for the echo reference; `echo_reference_chunks` when `record` is true |
| `log_frames` | `false` | Log every audio chunk of both nodes |
| `record` | `false` | Also start an [`audio2_record_node`](audio2_record_node.md) recording the captured audio, the audio before echo cancellation, and the echo reference |
| `record_pattern` | `audio2_recordings/{time}_{description}.wav` | File name pattern for `record` |

## Recording

To hear what echo cancellation does, record a take with and without it at once:

```bash
ros2 launch audio2_stream play_capture.launch.py record:=true
```

Play or speak something, then press Ctrl-C. `audio2_recordings/` (in the directory you launched from) then has three files of the same length: the cancelled audio, the raw audio (its name includes `before_echo_cancellation`), and the echo reference (`Echo_reference`).

## Listening for speech

To transcribe what the microphone hears, run [`audio2_stt_node`](audio2_stt_node.md) on the captured audio. Echo cancellation keeps the robot from transcribing its own speech. Start both together with:

```bash
ros2 launch audio2 stt.launch.py
ros2 topic echo /stt_result
```

## Checking echo cancellation

Echo cancellation removes little if either of these is wrong:

- **The microphone clips.** Clipped echo is no longer a copy of what was played, which is what the canceller models. The capture node warns when more than 0.1% of samples are at full scale. Lower the capture gain (see the [`alsa_gain`](https://github.com/rkent/alsa_gain) package) or the speaker volume until the raw recording peaks well below full scale, at most about −6 dBFS.
- **The reference's timing.** The echo must appear in the microphone between 0 and `echo_tail_ms` after the reference. With ALSA the lag is normally a few tens of milliseconds, since a device's delay leaves out its output latency. Compare the raw and reference recordings, which are aligned: cross-correlate them, and find the lag of the peak. If the echo comes before the reference (a negative lag), set `echo_delay_ms` to that negative amount, less a few milliseconds. If it comes later than `echo_tail_ms`, set `echo_delay_ms` to most of the lag, or raise `echo_tail_ms`.

The canceller needs the reference to hold still against the microphone: one that moves even a tenth of a millisecond a second loses most of its cancellation, and after a step it has to adapt again, letting the echo through for several seconds. So the reference moves with the devices' reported delays only when, averaged over a few seconds, they are more than 20 ms off. This happens once, a second after playback starts, when a device's first delay reading leaves out the time until it starts playing, and then only as the device's clock drifts from the system clock, a sample at a time. A jump of 100 ms or more (or two of the device's periods, if longer), such as after an underrun or overrun, moves the reference at once. It logs a warning ("timing ... jumped"). An occasional one is harmless. If they repeat, the device is dropping audio, and cancellation will suffer.

A speaker and microphone on different sound cards run on different clocks, and the echo drifts with the difference: about 0.1 ms a second for clocks 100 ppm apart, which limits cancellation however the reference is placed. A speaker and microphone on one card (such as a USB headset or speakerphone) share a clock.

## Notes

- Echo cancellation works whatever sample format the devices are opened with, since their audio is converted to float first.
- Each mic channel is cancelled separately against the same mono reference. A stereo capture costs twice the CPU of a mono one.
