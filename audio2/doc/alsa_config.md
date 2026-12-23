# ALSA configuration guide

## Mixer controls made by softvol

A `softvol` PCM adds a gain to a device that has no hardware volume control, such as the I2S ear
mikes. Its mixer control has some surprises:

- **The control appears only after the PCM is first used.** `softvol` creates its control on the
  sound card the first time the PCM is opened, not when the configuration is read. Until then,
  `amixer` and `alsa_gain` don't list it. Open the PCM once to create it, for example
  `arecord -D ros_mike -d 1 -q /dev/null`.
- **Changing the configuration doesn't change the control.** Once created, the control stays on the
  card with its old name and dB range until it is removed or the card's driver is reloaded. Editing
  `max_dB`, `min_dB` or the control's name has no effect on a control that already exists. Renaming
  it leaves the old control behind as well.
- **`amixer` and `alsactl` can't remove a control.** They can only read and set it.
- **Saved controls come back at boot.** The host's `alsactl store`, which runs at every clean
  shutdown, saves the card's controls in `/var/lib/alsa/asound.state`. The `alsactl restore` at
  boot creates them again. Deleting that file and rebooting doesn't help, because the shutdown
  saves the control again.
- **Containers share the control with the host.** The control belongs to the sound card in the
  kernel, which the host and every container use. A control created from a container's ALSA
  configuration also shows on the host, and only the host's saved state matters at boot. Define
  the PCMs and controls once on the host, in `/etc/alsa/conf.d`, and mount that file read-only into
  the container. [samples/99-ros.conf](../samples/99-ros.conf) is such a file, for the I2S ear
  mikes and a USB sound card.

## Replacing a control

Use `reset_control` from `alsa_gain`. It removes the control, opens a PCM so `softvol` creates the
control again from the current configuration, and saves the state:

```bash
ros2 run alsa_gain reset_control sndrpigooglevoi ros_mike_softvol_ctl --pcm ros_mike
```

On a host without ROS, run the script directly from a clone of
[alsa_gain](https://github.com/rkent/alsa_gain). It needs only Python and libasound:

```bash
python3 alsa_gain/alsa_gain/reset_control.py sndrpigooglevoi ros_mike_softvol_ctl --pcm ros_mike
```

Before and after running it:

- **Stop anything that uses the PCM first,** such as `alsa_gain_node`, a recording or a playback.
  ALSA removes the control even while the PCM is open, but the running program keeps using the
  removed control, not the new one.
- **Set the gain again afterwards.** The new control starts at the `softvol` default gain, not the
  old setting.
- **Save on the host.** In a container, `reset_control` doesn't save the state, because the boot
  restore reads the host's state file. Run `sudo alsactl store` on the host, or run the script
  there.

See [reset_control](https://github.com/rkent/alsa_gain/blob/main/alsa_gain/doc/Scripts/reset_control.md) for all its options, and
[alsa_gain_node](https://github.com/rkent/alsa_gain/blob/main/alsa_gain/doc/Nodes/alsa_gain_node.md) for watching and setting a control's
gain from ROS.
