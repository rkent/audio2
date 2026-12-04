# reset_control

## Description

Replaces an ALSA user control, such as one made by a `softvol` PCM, and saves the ALSA state.

A `softvol` PCM creates its control on the sound card the first time the PCM is opened. The control then stays on the card after the ALSA configuration changes, keeping its old name and dB range. The boot-time `alsactl restore` also brings back any control saved in `/var/lib/alsa/asound.state`. Neither `amixer` nor `alsactl` can remove a control, so `reset_control` does it:

1. It removes the control from the card. It also removes the `Capture Volume` and `Playback Volume` variants of the name, which `softvol` sometimes adds.
2. It opens the PCM given with `--pcm`, if any, so that `softvol` creates the control again from the current ALSA configuration. The new control starts at the `softvol` default gain, so set the gain again afterwards.
3. It saves the state with `alsactl store`, through `sudo` if it isn't running as root. In a container it skips this step: the boot-time restore reads the host's state file, so run `sudo alsactl store` on the host instead. A clean host shutdown also saves the state.

Stop anything that uses the PCM first, such as `alsa_gain_node`, a recording, or a playback. ALSA removes the control even while the PCM is open, but the running program then keeps using the removed control, not the new one.

## Arguments

| Argument | Description |
|----------|-------------|
| `card` | Sound card name, e.g. `sndrpigooglevoi` (see `aplay -l` or `arecord -l`) |
| `control` | Control name, e.g. `ros_mike_softvol_ctl` (see `amixer -c <card> controls`) |
| `--pcm <pcm>` | PCM to open after removing the control, so it creates the control again. Without it, the control is only removed |
| `--playback` | Open the PCM for playback instead of capture |
| `--no-store` | Don't save the ALSA state |

## Example Usage

```bash
# In ROS: replace the ear mikes' softvol control
ros2 run alsa_gain reset_control sndrpigooglevoi ros_mike_softvol_ctl --pcm ros_mike

# Only remove a control left by an old configuration
ros2 run alsa_gain reset_control sndrpigooglevoi mike_softvol

# On a host without ROS (only Python and libasound are needed)
python3 alsa_gain/alsa_gain/reset_control.py sndrpigooglevoi ros_mike_softvol_ctl --pcm ros_mike
```
