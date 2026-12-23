# Audio on Linux: ALSA or a sound server

audio2's nodes play and record sound through ALSA, the Linux sound system. ALSA can reach the
sound cards in one of two ways:

- **Through PulseAudio or PipeWire** (section 2): a sound server owns the sound cards, and ALSA
  programs, the audio2 nodes among them, are its clients, like any desktop program.
- **ALSA directly** (section 3): no sound server runs, and an ALSA configuration defines the
  devices the nodes use.

Section 1 helps you choose, and section 4 covers the ALSA tools for checking the result. This
guide is about the host. For nodes that run in a Docker container, set up the host first, then
see [Audio in a Docker container](docker_audio.md). For mixer controls that don't change when the
ALSA configuration does, see the [ALSA configuration guide](alsa_config.md).

## 1. ALSA or a sound server

| | Through PulseAudio or PipeWire | ALSA directly |
|---|---|---|
| Suits | A desktop, or a host that also runs desktop audio | A robot or other headless system |
| Sound server on the host | Running | Turned off |
| Sharing a card between programs | The server mixes | `dmix` and `dsnoop` in the ALSA configuration |
| Gain | The server's volumes (`pactl`, the desktop's volume applet) | ALSA mixer controls, and `softvol` where a card has none |
| Bluetooth audio, per-program volume | Yes | No |
| Latency | A little higher | Lowest |

Pick one for the whole host: while a sound server runs, it holds the cards, and programs that open
them directly fail with `Device or resource busy`.

## 2. Using PulseAudio or PipeWire

Most desktop distributions run a sound server already: PipeWire on most current ones, PulseAudio
on older ones. Check that it runs, as the user whose session has the sound:

```bash
pactl info   # "Server Name: PulseAudio (on PipeWire ...)" or "pulseaudio"
```

ALSA programs reach the server through ALSA's PulseAudio plugin, from `libasound2-plugins` on
Debian and Ubuntu. PipeWire's `pipewire-pulse` service speaks PulseAudio's protocol, so the plugin
works with either server. With the server's packages installed, a file in `/etc/alsa/conf.d`
(`99-pulse.conf` for PulseAudio, `99-pipewire-default.conf` for PipeWire's `pipewire-alsa`) makes
the ALSA `default` device go through the server while it runs, so the nodes' `default`
device is the server's default output (sink) and input (source). Choose those with
`pactl set-default-sink`, `pactl set-default-source`, or the desktop's sound settings.

The gain is the server's: `pactl set-sink-volume`, or the desktop's volume applet. Through ALSA,
the `pulse` mixer shows it as a `Master` control (the default sink's volume) and a `Capture`
control (the default source's volume).

You don't write an ALSA configuration of your own: the server's packages provide the `default`
device, and the server owns the cards and does the mixing.

## 3. Using ALSA directly

### 3.1 Turn off PulseAudio or PipeWire

**Check what is running:**

```bash
systemctl --user status pipewire.service pipewire-pulse.service wireplumber.service pulseaudio.service
fuser -v /dev/snd/*     # which processes have the sound devices open
```

**Turn it off.** These are per-user services, started by sockets, so stop and *mask* them:
otherwise the sockets start them again on the next connection. Most current distributions use
PipeWire:

```bash
systemctl --user mask --now pipewire.socket pipewire.service \
  pipewire-pulse.socket pipewire-pulse.service wireplumber.service
```

Older ones use PulseAudio:

```bash
systemctl --user mask --now pulseaudio.socket pulseaudio.service
```

Run these as the user who logs in to the desktop. To turn the server off for every user, use
`sudo systemctl --global mask` with the same unit names, then log out and in again. To turn it
back on, use `unmask` in place of `mask` and log out and in again. Units that don't exist on your
system just print a warning.

With PulseAudio's ALSA plugin installed, `/etc/alsa/conf.d/99-pulse.conf` makes the ALSA
`default` device go through PulseAudio, but only while a server runs. With the server off, your
own ALSA configuration's `default` (section 3.2) applies.

### 3.2 Define the devices: 99-ros.conf

An ALSA configuration on the host defines the devices the nodes use.
[samples/99-ros.conf](../samples/99-ros.conf) is an example. It defines a capture device,
`ros_mike`, and a playback device, `ros_speaker`, and makes them the `default` device. Its card
names are those of one robot, a mike on an I2S board (`sndrpigooglevoi`) and a USB sound card
(`Device`): change them for yours, then link it into the host's ALSA configuration, from the
audio2 repository's top directory:

```bash
sudo ln -s "$(pwd)/audio2/samples/99-ros.conf" /etc/alsa/conf.d/99-ros.conf
```

With a link, an edit of the file in the repository applies at once, with nothing to install
again. That has two consequences:

- **The file must be readable by every user that uses ALSA**, through every directory on its path.
  A repository under a private home directory (`drwx------`) works for that user and root only.
  For other users, copy the file instead:
  `sudo install -m 0644 audio2/samples/99-ros.conf /etc/alsa/conf.d/99-ros.conf`.
- **What the repository has checked out is the live configuration.** Switching to a branch with
  another version of the file changes the host's sound devices.

Programs read the configuration when they open a device, so a change applies to the next one
opened. A container gets the file's contents when it starts, so restart running containers after
a change.

Each device is a chain of ALSA plugins. A program opens the top of the chain, and each plugin
passes the sound to the next one, its *slave*, down to the card:

```
ros_mike     plug ──► softvol ──► dsnoop ──► hw                            (mike card)
             ros_mike  ros_mike_   ros_mike_   ros_mike_
                       softvol     dsnoop      direct

ros_speaker  plug ─────────► dmix ───────► hw                              (speaker card)
             ros_speaker     ros_speaker_  ros_speaker_
                             dmix          direct

default      asym: playback ros_speaker, capture ros_mike
```

#### Why each plugin

- **`hw`** (`ros_mike_direct`, `ros_speaker_direct`) is the card itself. It takes only the card's own sample formats,
  rates and channel counts, which can be few: many I2S mikes, for example, take only 32 bit
  samples at one rate. Only one program can open it at a time.
- **`dsnoop`** (`ros_mike_dsnoop`) lets several programs record from one capture device at once:
  several ROS nodes, or a node and `arecord` on the host. It opens the `hw` device once and hands
  each program a copy. Without it, the second program fails with `Device or resource busy`. The
  `ipc_key` names its shared memory: give each `dsnoop` and `dmix` its own key.
- **`dmix`** (`ros_speaker_dmix`) is the same for playback: it mixes the sound of several
  programs into one `hw` device. It runs the card at one sample format, rate and channel count,
  set in its `slave` section (16 bit, 48 kHz, stereo in the sample), which the card must support:
  list what it supports with `aplay -D hw:CARD=<card> --dump-hw-params -d 1 /dev/zero`.

  ALSA's own `sysdefault:CARD=<card>` device already has `plug` and `dmix` for USB sound cards
  (see `/usr/share/alsa/cards/USB-Audio.conf`), but not for most other cards. Defining the chain
  yourself, as the sample does, works for any card, and shows its format and rate in one place.
- **`softvol`** (`ros_mike_softvol`) adds a gain to a device that has no hardware volume
  control, as many I2S mikes don't. It creates a mixer control, `ros_mike_softvol_ctl`, on the
  card, from `min_dB` to `max_dB`. The control appears only after the device is first opened, and
  it keeps its range after the configuration changes: see the
  [ALSA configuration guide](alsa_config.md). A card with its own capture gain doesn't need it.
- **`plug`** (`ros_mike`, `ros_speaker`) converts between what a program asks for and what the device below it
  takes: sample format, rate and number of channels. Put it at the top of each chain, so programs
  can open the device with any format: `softvol`, `dsnoop` and `dmix` take only the formats of
  the device below them.
- **`asym`** (`default`) sends playback to one device and capture to another, so programs that
  open `default` play to `ros_speaker` and record from `ros_mike`.

The `ctl.` entries name a *mixer* for each device, for `alsamixer -D` and `amixer -D`:
`ctl.ros_mike` is the mike's card, and `ctl.ros_speaker` and `ctl.!default` are the speaker's
card. A device needs a `ctl.` entry of its own name to be used as a mixer, as in
`amixer -D ros_mike`: its `pcm.` entry isn't enough. So plain `alsamixer` shows the speaker's controls.

#### The period and buffer of dsnoop and dmix

`dsnoop` and `dmix` run the card with a period and buffer of their own, whatever a program asks
for. Unless their `slave` section sets them, these are ALSA's defaults of 6000 frames (125 ms at
48 kHz) per period and a buffer of several periods. The sample sets both, to a 20 ms period
(960 frames at 48 kHz) and four periods of buffer:

```
  slave {
    pcm ros_mike_direct
    period_size 960
    buffer_size 3840
  }
```

The period matters for echo cancellation. `dsnoop` and `dmix` move their position, and so the
delay a program reads (`snd_pcm_delay`), a whole period at a time. audio2 dates each chunk of
captured and played audio from that delay, so with a 125 ms period the date of a chunk can be
off by up to 125 ms. That is more than the 100 ms audio2 takes for a break in the audio, such as
an overrun, so echo cancellation starts over again and again, and audio2_node logs, once every
5 seconds:

```
Captured audio's timing for <...> jumped by 207.4 ms (an overrun?); echo cancellation will re-adapt
```

or `Played audio's timing jumped by ...` for the speaker. audio2 logs the period a device opens
with when it is much longer than the one asked for (`Audio device default opened for <...> with
a period of 6000 frames (125.0 ms), not the 1024 asked for`), and then allows two periods before
it takes a jump for a break. That stops the warnings, but echo cancellation still works best
with the short period.

To see the period and buffer a device gives:

```bash
arecord -D ros_mike -v -d 1 -f S32_LE -r 48000 -c 1 /dev/null 2>&1 | grep -E 'period_size|buffer_size'
aplay -D ros_speaker -v -d 1 -f S16_LE -r 48000 -c 2 /dev/zero 2>&1 | grep -E 'period_size|buffer_size'
```

Choose a period that the sample rates programs use divide exactly. `plug` converts a program's
rate to the card's at the ratio of their periods, which are whole numbers of frames, so a period
that doesn't divide plays the audio at a slightly wrong rate. With a 1024-frame period at 48 kHz,
audio at 44.1 kHz gets a 940-frame period and plays at 48000 × 940 / 1024 = 44062.5 Hz, 0.085%
slow. That is inaudible, but the echo drifts away from the echo reference by 0.85 ms every second,
and echo cancellation stops working. 20 ms (960 frames at 48 kHz) divides exactly for 44.1,
22.05, 16 and 8 kHz. The same holds for `plug` directly on a card that takes only 48 kHz: there
the program's period sets the card's, so audio2 asks for 20 ms periods by default
(`device_period_ms`).

The period must also be one the card supports (see its `--dump-hw-params`). A change takes effect
only once no program has the device open, so stop the programs that use it first.

#### Adapting it to your hardware

1. **Card names:** change the sample's mike card and speaker card to your cards' names, from
   `arecord -l` and `aplay -l`. They appear in the `card` lines. For example, if `arecord -l` gives the following entry:
```
   **** List of CAPTURE Hardware Devices ****
card 2: sndrpigooglevoi [snd_rpi_googlevoicehat_soundcar], device 0: Google voiceHAT SoundCard HiFi voicehat-hifi-0 [Google voiceHAT SoundCard HiFi voicehat-hifi-0]
  Subdevices: 1/1
  Subdevice #0: subdevice #0
```
  then the `card` value is `sndrpigooglevoi`.

2. **Speaker format:** set the `format`, `rate` and `channels` of `ros_speaker_dmix` to ones
   your speaker card supports. `plug` converts for programs that ask for others.
3. **Mike gain:** if the mike card has its own capture gain, you can drop `softvol` and point
   `ros_mike` at `ros_mike_dsnoop`. Otherwise, set `min_dB` and `max_dB` for your mike. After
   changing them, or the control's name, replace the control on the card with `alsa_gain`'s
   [reset_control](https://github.com/rkent/alsa_gain/blob/main/alsa_gain/doc/Scripts/reset_control.md). (You can also define a softvol for an output device if it does not have its own hardware colume control).
4. **Mike format:** if the mike records only one channel, or one rate, nothing changes: `plug`
   converts for programs that ask for others.
5. **`ipc_key`:** if another ALSA configuration on the host already uses the same key, choose
   another.

Then check each device with the tools in section 4, on the host and, once it runs, in the container
(see [Audio in a Docker container](docker_audio.md)).

## 4. Basic ALSA tools

These come with `alsa-utils`, and work the same on the host and in the container.

**List cards and devices:**

```bash
aplay -l                 # playback cards, e.g. "card 1: Device [USB Audio Device], device 0: ..."
arecord -l               # capture cards
aplay -L                 # playback devices by name
arecord -L               # capture devices by name
cat /proc/asound/cards   # card numbers and names
```

A card's *name* is the word after its number, such as `Device` above. Use names, not numbers, in
configuration: the numbers can change between boots, as USB devices are found in a different
order.

Ideally, your configuration sets the "default" device to be the correct speaker and microphone for your system. If not, the various alsa commands need to specify the alsa device by name using the additional option "-D <playback_device>" or "-D <capture device>". Use your own
device names: `default`, a device from your ALSA configuration (`ros_speaker` and `ros_mike` with
the sample in section 3.2), or a card's own devices such as `hw:CARD=<card>`. Through a sound
server, use `default` or `pulse`. 

**Play a test sound:**

```bash
speaker-test -c 2 -t wav -l 1    # "Front left", "Front right", once
speaker-test -c 2 -t sine -f 440 # a 440 Hz tone until Ctrl+C
```

**Record, then play back:**

```bash
arecord -f cd -d 5 test.wav   # 5 seconds, 16 bit, 44.1 kHz, stereo
aplay test.wav
```

Without `-f`, `arecord` records 8 bit mono at 8 kHz. `-f cd` is a better test format. A device
with `plug` (section 3.2) converts any format. A card's raw `hw` device takes only the formats the
card itself has: list them with `arecord -D hw:CARD=<card> --dump-hw-params -d 1 /dev/null` (or
`aplay -D hw:CARD=<card> --dump-hw-params -d 1 /dev/zero`).

**Show or set the gain:**

```bash
alsamixer                       # the default mixer; F6 picks another card
alsamixer -D <device>           # a device's mixer
amixer -D <device> scontrols    # list a device's controls
amixer -c <card> sget <control> # show one control
amixer -c <card> sset <control> 70%
```

To see a mike's level in dBFS while you set its gain, run `alsa_gain`'s
[level_meter](https://github.com/rkent/alsa_gain/blob/main/alsa_gain/doc/Scripts/level_meter.md) in another terminal:
`ros2 run alsa_gain level_meter -D <capture device>`.

In `alsamixer`, F3 and F4 switch between playback and capture controls. A capture-only control,
such as one made by `softvol` for a mike, shows under F4.
