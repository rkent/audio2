# alsa_gain_node

## Description

ROS2 node for monitoring and controlling ALSA mixer volume levels. This node publishes the current gain (volume) and mute status of an ALSA mixer control at a regular interval and responds to requests to change the gain or mute state.

## Publishers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `alsa_gain` | `alsa_gain_msgs/msg/AlsaGain` | Publishes current volume percentage and mute status |

## Subscribers

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `alsa_gain_set` | `alsa_gain_msgs/msg/AlsaGain` | Receives requests to set volume percentage or mute status |

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `control` | string | `"auto"` | Name of the ALSA mixer control to monitor/control, or `"auto"` (or empty) to choose the device's main volume control (see below) |
| `device` | string | `"default"` | ALSA mixer device, as for `amixer -D`: `default`, a card such as `hw:0` or `hw:CARD=PCH`, or a `ctl.` device of your ALSA configuration. Not a PCM device such as `hw:CARD=PCH,DEV=0`, which has no mixer. If it cannot be opened, the node logs the mixer devices it finds |
| `publish_period` | double | `5.0` | Seconds between publications of the gain, which is also published whenever it changes. Must be positive |

## Example Usage

```bash
# Run with default parameters (main volume control, e.g. Master or Speaker, on default device)
ros2 run alsa_gain alsa_gain

# Run with custom mixer control
ros2 run alsa_gain alsa_gain --ros-args \
  -p control:="PCM"

# Run with custom device, publishing every 2 seconds
ros2 run alsa_gain alsa_gain --ros-args \
  -p device:="hw:0" \
  -p publish_period:=2.0
```

## Choosing the control automatically

With `control` set to `"auto"`, the node chooses the control when it opens the device:

1. the first of `Master`, `Speaker`, `PCM`, `Headphone` and `Capture` that the device has;
2. otherwise, the first control with a playback volume;
3. otherwise, the first control with any volume, such as a capture-only `softvol` control.

The node logs the control chosen and the device's controls (list them yourself with
`amixer -D <device> scontrols`). The published `control` is the name chosen.

## Notes

- The node will only respond to `alsa_gain_set` messages that match the configured `device`, and whose `control` is the control's name or the configured `control`. So with `control` `"auto"`, a request may name `"auto"` (or leave it empty), or the control chosen
- A request's `percent` is empty to leave the volume alone, one value for every channel, or a value per channel, each 0 to 100. The node ignores, with a warning, a request with another number of values or a value out of range
- Volume changes are only applied if they differ from the current value to minimize ALSA calls
- If the device or control cannot be opened, the node logs why and exits with status 1
- Each publication is logged at DEBUG; run with `--ros-args --log-level alsa_gain_node:=debug` to see them
- The node uses a separate thread to monitor mixer events and can publish changes immediately when they occur
