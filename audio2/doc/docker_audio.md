# Audio in a Docker container

audio2's nodes can run in a Docker container and still play and record on the host's sound
cards. The container follows the host's setup, so set up the host first, as
[Audio on Linux](linux_audio.md) describes:

- **Through PulseAudio or PipeWire** (section 1): the container is a client of the host's sound
  server, through the server's socket.
- **ALSA directly** (section 2): the container opens the host's sound cards itself, with the
  host's ALSA configuration.

Section 3 checks the sound from inside the container, and section 4 runs the audio2 nodes there.

## 1. Through PulseAudio or PipeWire

**Run the container** with the server's socket, and without `/dev/snd`, so that nothing in the
container can bypass the server:

```bash
docker run -it --rm \
  --user $(id -u):$(id -g) \
  -v $XDG_RUNTIME_DIR/pulse:$XDG_RUNTIME_DIR/pulse \
  -e PULSE_SERVER=unix:$XDG_RUNTIME_DIR/pulse/native \
  <image> bash
```

- **User:** the server accepts clients that run as the same user ID as the host user whose
  session runs it. PulseAudio also accepts another user that has its cookie: mount
  `~/.config/pulse/cookie` read-only into the container and set `PULSE_COOKIE` to its path.
- **ALSA configuration:** the container needs only the PulseAudio plugin's, which makes the
  server the `default` device (see the image, below). It doesn't need the host's device
  definitions, such as `99-ros.conf`: the server owns the cards and does the mixing.
- **`--group-add`** isn't needed, since the container gets no `/dev/snd`.
- **Shared memory:** clients pass audio to the server through shared memory. Current servers
  share it over the socket, which works from a container. If playback fails or stutters with
  shared memory errors, add `--ipc=host` and `-v /dev/shm:/dev/shm`, or turn shared memory off
  in the container with `enable-shm = no` in `/etc/pulse/client.conf`.

**The image** needs ALSA's PulseAudio plugin, so that ALSA programs, such as the audio2 nodes and
`aplay`, play and record through the server, and it must be the default ALSA device. On Debian
and Ubuntu:

```bash
apt-get install -y libasound2-plugins alsa-utils
cp /etc/alsa/conf.d/99-pulseaudio-default.conf.example /etc/alsa/conf.d/99-pulseaudio-default.conf
```

That file sets `pcm.!default` and `ctl.!default` to `pulse`. The nodes' `default` device is then
the server's default sink and source, chosen on the host.

PipeWire also has a native ALSA plugin, `pipewire-alsa`, which uses the `pipewire-0` socket in
`$XDG_RUNTIME_DIR` in place of `pulse/native`. The PulseAudio route above works with both servers.

## 2. ALSA directly


The container needs four things from `docker run`:

| Option | Why |
|--------|-----|
| `--device /dev/snd` | The sound cards' device nodes. |
| `--group-add $(getent group audio \| cut -d: -f3)` | Permission to open them. The nodes belong to the host's `audio` group, and its group ID can differ from the image's, so add the host's ID. |
| `-v /etc/alsa/conf.d/99-ros.conf:/etc/alsa/conf.d/99-ros.conf:ro` | The host's ALSA configuration ([Audio on Linux](linux_audio.md), section 3.2), read-only, at the same path. If it is a link, Docker follows it and mounts the file it points to. ALSA in the container reads `/etc/alsa/conf.d` like the host does. Mount only your own files, not the whole directory: the host's other files there can name plugins the image doesn't have. |
| `--ipc=host` | `dmix` and `dsnoop` share a device through System V shared memory. With the host's IPC namespace, programs on the host and in every container share the same devices. Without it, the first one to open a device keeps it to itself. |

For example:

```bash
docker run -it --rm \
  --device /dev/snd \
  --group-add $(getent group audio | cut -d: -f3) \
  -v /etc/alsa/conf.d/99-ros.conf:/etc/alsa/conf.d/99-ros.conf:ro \
  --ipc=host \
  <image> bash
```

**The image:**

- It needs `alsa-utils` for the ALSA tools (section 3). ROS images already have the ALSA library.
- It should have no ALSA configuration of its own, such as `/etc/asound.conf`. Keep the
  configuration in one place, on the host, so the host and the container can't drift apart.
  Mixer controls are shared anyway (see the [ALSA configuration guide](alsa_config.md)).
- Run as a user with the same user ID as the host's user, or set `ipc_perm 0666` on your `dmix`
  and `dsnoop` devices. Their shared memory is otherwise open only to the user who created it.

## 3. Checking the sound in the container

Run the ALSA tools ([Audio on Linux](linux_audio.md), section 4) in the container, as on the host:

```bash
aplay -L                          # the devices: your ALSA configuration's, or pulse
speaker-test -c 2 -t wav -l 1     # "Front left", "Front right" on the default device
arecord -f cd -d 5 test.wav && aplay test.wav
```

If `aplay -L` doesn't list your configuration's devices, the configuration isn't mounted (ALSA
directly), or the PulseAudio plugin isn't installed (through a sound server). `Permission denied`
on `/dev/snd` means a missing `--group-add`. A connection error from the PulseAudio plugin means
the sound server's socket isn't mounted, or the container runs as another user.

## 4. audio2 in the container

The nodes open ALSA devices by name, so they work the same in a container as on the host:

| Node | Parameters | Default |
|------|------------|---------|
| [`audio2_play_node`](../../audio2_stream/doc/Nodes/audio2_play_node.md) | `device_name`: the playback device | `default` |
| [`audio2_capture_node`](../../audio2_stream/doc/Nodes/audio2_capture_node.md) | `device_name`: the capture device; `channels`, `samplerate` | `default`, 2, 48000 |
| [`alsa_gain_node`](https://github.com/rkent/alsa_gain/blob/main/alsa_gain/doc/Nodes/alsa_gain_node.md) | `device`: the device with the mixer control; `control`: its name | `default`, `auto` |

With a configuration that sets the `default` device, such as the sample `99-ros.conf` or a sound
server, the defaults work. Name another device to use it:

```bash
ros2 launch audio2 play_file.launch.py                                     # play on default
ros2 launch audio2_stream play.launch.py device_name:=ros_speaker   # another device
ros2 launch audio2 capture_loopback.launch.py capture_device:=ros_mike     # record and play
ros2 launch audio2 alsa_gain.launch.py                                     # the main volume
ros2 launch audio2 alsa_gain.launch.py device:=ros_mike                    # the mike's gain
```

Text-to-speech plays through `audio2_play_node`, so it uses the same device.

**Formats:** `audio2_capture_node` asks for its `channels` and `samplerate`. A device with `plug`,
such as `ros_mike` in the sample configuration, or the sound server, converts them for any card.
A card's raw `hw` device works only with the card's own formats.

**Gain:** `alsa_gain` with `control` `auto` finds the main volume control: `Master` through a
sound server, or the card's own, such as `Speaker`, with ALSA directly. Mixer controls belong to
the sound card, so a change in the container also shows on the host. With ALSA directly, a
`softvol` control that needs replacing is replaced with `ros2 run alsa_gain reset_control`; save
the state on the host, as the [ALSA configuration guide](alsa_config.md) explains.
