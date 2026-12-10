# alsa_gain

Tools for the gain of ALSA sound devices on Linux: a ROS node that reports and sets a mixer
control's volume and mute state, and two scripts for setting up a mike.

| Executable | What it does |
|---|---|
| [`alsa_gain`](doc/Nodes/alsa_gain_node.md) | Runs `alsa_gain_node`. It publishes a mixer control's volume and mute state on `alsa_gain`, every `publish_period` seconds and whenever they change, and sets them from requests on `alsa_gain_set`. The messages are `alsa_gain_msgs/msg/AlsaGain`. |
| [`level_meter`](doc/Scripts/level_meter.md) | Shows a capture device's level in dBFS as you speak, to help set a mike's gain. |
| [`reset_control`](doc/Scripts/reset_control.md) | Replaces an ALSA user control, such as a `softvol` control, after its configuration changes. |

For example, to report the main volume control of the default device:

```bash
ros2 run alsa_gain alsa_gain
ros2 topic echo /alsa_gain
```

`audio2`'s `alsa_gain.launch.py` reports a control's gain once, after optionally setting it.

## Installing

The package is Linux-only. It needs pyalsaaudio (`python3-alsaaudio`), and `alsa-utils` for
`reset_control`. rosdep installs both:

```bash
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to alsa_gain
```

For setting up ALSA devices and their gain controls, see `audio2`'s
[Linux audio](../audio2/doc/linux_audio.md) and [ALSA configuration](../audio2/doc/alsa_config.md)
guides.
