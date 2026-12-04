# level_meter

## Description

Shows the level of an ALSA capture device, such as a mike, continuously, in dBFS. For each
channel, every update, it shows:

- the **RMS** level: the average loudness;
- the **peak** level: the loudest sample;
- a bar from `--floor` (-60 dBFS by default) to 0 dBFS, filled to the RMS level, with `|` at the
  peak;
- **hold**: the highest peak of the last `--hold` seconds;
- **CLIP** when a peak reaches full scale, for `--hold` seconds.

0 dBFS is full scale, the loudest level the device can record. The RMS level of a full-scale sine
is -3 dBFS.

It records 32 bit samples with `arecord`, so the device must take them. A device with `plug`, such
as `ros_mike` in the sample ALSA configuration, converts for any card. A card's raw `hw` device
works if the card records 32 bit samples.

It shares the device with other programs if the device has `dsnoop`, as `ros_mike` does, so it can
run while ROS nodes record.

## Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `-D`, `--device` | `default` | Capture device, e.g. `ros_mike` |
| `-c`, `--channels` | `2` | Number of channels |
| `-r`, `--rate` | `48000` | Sample rate in Hz |
| `-i`, `--interval` | `0.1` | Seconds between updates |
| `--floor` | `-60` | dBFS at the left end of the bar |
| `--hold` | `2` | Seconds to hold the highest peak, and CLIP |
| `--lines` | | Print a line per update instead of redrawing in place. This is the default when the output is not a terminal |

## Example Usage

```bash
# In ROS: the ear mikes, after their softvol gain
ros2 run alsa_gain level_meter -D ros_mike

# The mike card itself, before any softvol gain
ros2 run alsa_gain level_meter -D hw:CARD=sndrpigooglevoi

# A line per second, e.g. to log it
ros2 run alsa_gain level_meter -D ros_mike -i 1 --lines

# On a host without ROS (only Python and arecord are needed)
python3 alsa_gain/alsa_gain/level_meter.py -D ros_mike
```

The display:

```
ch1  RMS  -31.9  peak  -20.6  [###################------|--------------]  hold  -20.6
ch2  RMS  -39.8  peak  -23.0  [#############-----------|---------------]  hold  -23.0
```

Stop it with Ctrl+C.
