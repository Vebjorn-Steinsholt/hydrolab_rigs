# wave_probe

An HC-SR04 ultrasonic wave probe: an Arduino UNO R4 WiFi (firmware in
[firmware/hcsr04_probe/](../firmware/hcsr04_probe/hcsr04_probe.ino)) pings 20 times a second,
and `wave_probe_node` on the probe Pi (RPi4) turns the echo times into ROS messages in the
rig's namespace. Why it is built this way, what it can do and what is left:
[wave_probe_sketch.md](../sketches/wave_probe_sketch.md). Running it as a service:
[rpi/README.md](../rpi/README.md#the-probe-pi-rpi4), *The probe Pi*.

Below 1.0 s and on steep waves the probe reads low (the sketch's *What it can do*): use WP1
there.

## What the node publishes

In the namespace it is started in (`/wavemakers/<wavemaker>`, set by `probe.sh`):

| Name | Type | What |
|---|---|---|
| `probe_range` | `sensor_msgs/Range` | Distance from the sensor to the water, m. `inf` when no echo came back. |
| `surface_elevation` | `wave_probe_interfaces/SurfaceElevation` | zero − range, m, positive upwards; `nan` for an invalid echo. Published only after a zero. |
| `zero_measurement` | service, `wave_probe_interfaces/ZeroMeasurement` | Sets the zero (below). |

Both topics are reliable, depth 100. The stamp is when the sound reached the water (the trigger
plus half the echo), on the Pi's clock: the Arduino's `micros()` is mapped to it by a straight
line fitted to the lowest arrival delays (`ClockFit` in `probe_serial.py`), minus
`latency_floor_s`.

## The zero

Over still water, before the first run:

```bash
ros2 service call /wavemakers/ladertanken/zero_measurement \
    wave_probe_interfaces/srv/ZeroMeasurement "{duration: 10.0}"
```

The node averages the valid ranges over `duration` (1–120 s) and uses the mean as the zero.
It refuses, and keeps the old zero, when more than `dropout_warn` of the samples have no echo or
when their std is above `zero_max_std` (water not still). The zero is lost when the node
restarts: zero again after every restart of the node or of `probe@`.

Set the air temperature before the zero, every session: it changes from day to day, and 1 °C
moves the range by about 0.5 mm at 0.29 m.

```bash
ros2 param set /wavemakers/ladertanken/wave_probe_node air_temp_c 21.5
```

Or on the wavemaker's web page: *Air temperature* and **Zero probe** under *Water surface* do
both, the temperature first.

A restart of the node or of `probe@` goes back to `wave_probe.yaml`'s `air_temp_c` (or
`AIR_TEMP_C` in `/etc/default/probe`, if set): set the temperature again, then zero again.
`AIR_TEMP_C` is left unset on the RPi4, since a fixed value is wrong on most days.

## Parameters

In [config/wave_probe.yaml](config/wave_probe.yaml). Only `air_temp_c` can be changed while the
node runs; the rest are read at start.

| Parameter | Default | What |
|---|---|---|
| `port` | `/dev/wave_probe` | The Arduino's serial port (the udev rule [rpi/99-wave-probe.rules](../rpi/99-wave-probe.rules) makes the name). |
| `baud` | 115200 | As the firmware. |
| `frame_id` | `wp_us1` | The messages' `frame_id`. |
| `air_temp_c` | 20.3 | Air temperature, °C (−10 to 50), for the speed of sound: c = 331.3 + 0.606 T m/s. |
| `min_range_m`, `max_range_m` | 0.02, 4.0 | Ranges outside these are invalid (no elevation, not used in a zero). |
| `field_of_view_rad` | 0.26 | Written into `Range`; the node does not use it. |
| `fit_window_s`, `fit_block_s` | 300, 10 | The clock fit: the lowest delay per block, a straight line over the window. |
| `latency_floor_s` | 0.002 | The shortest USB and serial delay, subtracted from the stamps. |
| `reopen_s` | 2.0 | How often to retry the port after an unplug or before the Arduino appears. |
| `dropout_warn` | 0.10 | Warn when more than this share of the last 60 s had no echo; also the zero's limit. |
| `zero_max_std` | 0.002 | The zero's largest std, m. |

## The serial line

One ASCII line per ping, 115200 baud:

```
seq,t_us,echo_us
```

| Field | What |
|---|---|
| `seq` | Ping number since boot, +1 per line. A jump means lines were lost: the node logs it. |
| `t_us` | `micros()` at the trigger; wraps after about 71 minutes (the node unwraps it). |
| `echo_us` | Echo pulse length, µs; 0 = no echo within 30 ms. |

Range = `echo_us` × 1e-6 × c / 2. The conversion, the limits and the stamps are on the Pi, so
they change without reflashing. Opening the port resets the Arduino: the node skips lines until
one parses, and restarts the clock fit after any reset.

## Recording, and `probe_bag_to_csv`

Record on the RPi4 (the RPi5 has no `wave_probe_interfaces`), started before `play_dat`, and
stop it with one Ctrl-C so `metadata.yaml` is written:

```bash
ros2 bag record -s mcap -o check5_probe /wavemakers/ladertanken/surface_elevation \
  /wavemakers/ladertanken/probe_range
```

`probe_bag_to_csv` turns the bag into a CSV that `transfer_function` reads
(`time_s,eta_m`): the stamps on a 20 Hz grid, short gaps interpolated and counted, resampled to
the motion file's rate. With `--played` (`play_dat`'s record) the time column is `file_time_s`:
time 0 is the motion file's time 0, and the bag before it is kept at negative times, from a
whole second (for `transfer_function`'s stillness check). `transfer_function` then finds every
run with no `--offset-s`; given anyway, `--offset-s` is in file time (0: on time).

```bash
ros2 run wave_probe probe_bag_to_csv check5_probe -o probe.csv \
  --played check5_played_<YYYYmmdd-HHMMSS>.txt
ros2 run rig_controller transfer_function check5.dat ladertanken --run N --record probe.csv \
  --probe eta_m --probe-distance-m <x> --depth-m <h> -o hc_runN
```

| Option | What |
|---|---|
| `bag` | The bag folder, or one `.mcap` file in it. |
| `-o`, `--output` | The CSV to write (required). |
| `--played` | `play_dat`'s record: its file t0 becomes time 0, in a `file_time_s` column, and the bag before it is kept. Without it, `time_s` from 0 at the first stamp. |
| `--topic` | The elevation topic; default the only `SurfaceElevation` topic in the bag. |
| `--rate-hz` | The output rate; default 50, as `generate_waves` writes. |
| `--max-gap-share` | Refuse when more than this share of the grid is gaps; default 0.10. |

It warns about a gap of 1 s or more, a bag that ends before the record's last goal, and a zero
that changed during the bag. Exit codes: 0 written, 1 refused (too many gaps, a late start, the
wrong rate), 2 bad input (no bag, no elevation topic, an unreadable record).

## Build and test

```bash
colcon build --packages-select wave_probe_interfaces wave_probe
colcon test --packages-select wave_probe && colcon test-result --verbose
```

The node's timing tests can pass on the laptop and fail on the RPi4 (newer rclpy): run them on
both after a change to the node.
