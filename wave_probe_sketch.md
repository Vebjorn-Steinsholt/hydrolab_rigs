# Sketch: the ultrasonic wave probe (HC-SR04, Arduino, RPi4)

An HC-SR04 on an Arduino UNO R4 WiFi, read by `wave_probe_node` on an RPi4, publishes
`probe_range` and, after a zero, `surface_elevation` (η) in the rig's namespace. It is the probe
that stages 1 and 2 of [gain_estimation_sketch.md](gain_estimation_sketch.md) need.

**Done and in the code** (why, in `git show 1c0794f:ultrasonic_probe_sketch.md` and
`git show 1c0794f:wave_probe_node_sketch.md`): the firmware (`firmware/hcsr04_probe/`), the node
and `probe_serial.py` with their 43 tests, `wave_probe_interfaces` (the zero service and
`SurfaceElevation`), the yaml, `rpi/99-wave-probe.rules`, and chrony with the RPi4 following
the RPi5.

**What it can do** (2026-12-01, Ladertanken, depth 1.0 m, 0.37 m above the water, next to WP1 at
3 m; `~/wave_sessions/2026-12-01_check3` and `_check4`):

- Agrees with WP1 (recalibrated, 0.0244 m/V) within 0.7 % at 1.0–1.8 s; coherence 1.000;
  0 % dropouts.
- **Reads low below 1.0 s:** 0.92–0.93 at 0.8 s, 0.98 at 0.9 s. Probably the cone (about
  10 cm across at 0.37 m) against a 1 m wave. Use WP1 there.
- **Reads low on steep waves:** at 1.5 s, 0.996 / 0.971 / 0.966 at 1/60 / 1/40 / 1/28, with
  0 % dropouts even at 1/28. The crests are lost, not the troughs, so the dropout share doesn't
  show it.
- Zero over still water: std 0.3 mm; still water after it −0.17 mm; a zero during a wave is
  refused (std 6.9 mm).
- Stamps against `play_dat`'s timeline +8 ppm, rms 1.9 ms.

**Practical:** source `~/ros_ws/install/setup.bash` in every RPi4 shell; record the bag on the
RPi4 (the RPi5 lacks `wave_probe_interfaces`); stop it with one Ctrl-C so `metadata.yaml` is
written.

## What is left, in order

| # | What | Why now | Size |
|---|---|---|---|
| 1 | `probe_bag_to_csv` | The probe's bag into `transfer_function` with time 0 from `play_dat` (homework.md, item 4) | coded and tested; rig check left |
| 2 | Run the probe as a service on the RPi4 | Today it is started by hand in a shell | 2 files + README |
| 3 | The stamp creep | Phase (the gain sketch's *Later*) needs it; \|gain\| doesn't | investigation |
| 4 | Checks left: latency floor, clocks, unplug, soak | Before the probe runs unattended | rig time |
| 5 | Below 1.0 s and steep waves | Decide: WP1 there, or a correction | decision |
| 6 | Docs | `wave_probe/README.md`; README *Lab computers*; TODO's sketch list | small |

## 1. `probe_bag_to_csv`

**Status (2026-12-02):** coded (`wave_probe/src/probe_bag_to_csv.py`), installed and listed in
`package.xml`; 35 tests in `wave_probe/test/test_probe_bag_to_csv.py`, flake8 and pep257 clean.
Run on the check3 and check4 bags without `--played`: no gaps, zero 0.3432 / 0.3434 m, the same
rows as the one-off's `probe.csv` and within 0.01 mm of it except the first and last 0.5 s
(edge padding). Uncommitted.

**Left:** the end-to-end check with `--played` (homework.md, rig step 4): with the record's
`file t0` as time 0, `transfer_function`'s anchor (no `--offset-s`) should come out near 0
(the drive's lag).

```bash
# RPi4, before play_dat starts; one Ctrl-C after the file ends
ros2 bag record -s mcap -o check5_probe /wavemakers/ladertanken/surface_elevation \
  /wavemakers/ladertanken/probe_range
# laptop
ros2 run wave_probe probe_bag_to_csv check5_probe -o probe.csv \
  --played check5_played_<YYYYmmdd-HHMMSS>.txt
ros2 run rig_controller transfer_function check5.dat ladertanken --run N --record probe.csv \
  --probe eta_m --probe-distance-m <x> --depth-m <h> -o hc_runN
```

Below 1.0 s the probe reads 2–8 % low (*What it can do*): use WP1 there.


## 2. The probe as a service on the RPi4

Not implemented: `rpi/probe.sh` and `rpi/probe@.service` don't exist yet.

**Where:** in `rpi/`, next to `soft_stop.sh` and `soft_stop@.service`. The RPi4 today has a
flat `~/ros_ws/src/` (`wave_probe`, `wave_probe_interfaces`, rsynced), so it has no `rpi/`.
**Recommended: clone the repo on the RPi4 as on the RPi5** and build only the probe
(`colcon build --packages-select wave_probe_interfaces wave_probe`; delete the flat copies
first, or colcon finds each package twice). Then the unit, the rule and the README arrive with
`git pull`, and `probe.sh` can log the commit as `run.sh` does (TODO 59). The alternative,
shipping both files inside `wave_probe`, keeps the rsync but puts the probe Pi's units in a
different place from every other Pi's.

- **`rpi/probe.sh`:** source ROS and the workspace, check `ROS_DOMAIN_ID`, echo the commit,
  then `exec ros2 run wave_probe wave_probe_node --ros-args -r __ns:=/wavemakers/$RIG_PI
  --params-file <share>/config/wave_probe.yaml -p air_temp_c:=$AIR_TEMP_C`.
- **`rpi/probe@.service`:** as `soft_stop@.service` (`User=%i`, `KillSignal=SIGINT`),
  with `EnvironmentFile=/etc/default/probe` (`ROS_DOMAIN_ID`, `RIG_PI`, `AIR_TEMP_C`),
  `Wants=`/`After=time-sync.target`, and `Restart=on-failure`: a USB unplug should not need a
  person, and the probe moves nothing (the rig units use `Restart=no`).
- **On the RPi4:** `sudo systemctl enable chrony-wait.service`, so `time-sync.target` waits
  for the clock's first step.
- **`rpi/README.md`, *The probe Pi*:** Ubuntu Server 24.04, ROS 2 Jazzy, the clone and build
  above, the rule, `/etc/default/probe`, the service, wired Ethernet, and chrony (the RPi5
  serves with `allow 192.168.1.0/24` and `local stratum 10`; it had `systemd-timesyncd`,
  which can't serve).

## 3. The stamp creep

The floor of `receive − stamp` per 30 s, which should stay at 2.2–2.8 ms, rises about
0.1 ms/min: on the RPi5 (2.2 → 3.5 ms over 10 min on 2026-11-24, chrony settled: offset 14 µs,
skew 0.036 ppm), and in an RPi4-only bag too, on one clock. So the cause is in the node's
stamping or `ClockFit`, not chrony, and fitting against `CLOCK_MONOTONIC_RAW` is not the fix.
**Next:** log the raw (`t_send`, arrival) pairs on the RPi4 and replay `ClockFit` offline.

## 4. Checks left

Passed: the Arduino alone; the node (20 Hz, range within the ruler); the zero; against WP1 at
1.0–1.8 s.

1. **The latency floor.** Wire the Arduino's trigger pin also to a GPIO on the RPi4, and stamp
   its rising edge with `gpiomon` (libgpiod). The median of (edge time − mapped `t_trigger`)
   over 10 min is the error left in `latency_floor_s` (2 ms, an estimate). Correct the default
   by that amount, and note it in COMMISSIONING.md.
2. **The clocks** (partly, 2026-11-23: ε +365…+370 ppm, stamps scatter 77 µs): over 1 h, ε is
   steady within 20 ppm and the fit's rms below 1 ms; `chronyc tracking` on the RPi4 below 1 ms
   against the RPi5.
3. **Unplug and reset:** pull the USB cable for 10 s: one warning, then data again within 5 s.
   Press the Arduino's reset button: one `restart at seq 0`, no stamp jump over 5 ms. With the
   service (item 2), also: the unit keeps running throughout.
4. **An hour's soak** (partly: 30 min, 0 lost, 1 bad): no lost lines, and the node's memory
   (`ps -o rss`) is steady.

## 5. Below 1.0 s and on steep waves

Decide one of:

- **WP1 below 1.0 s and above 1/40** (no code; say so where the probe is used: `probe_gain`,
  the gain sketch);
- **a correction per period** from the 2026-12-01 ratios (0.92 at 0.8 s, 0.98 at 0.9 s), which
  needs 0.6 and 0.7 s measured and holds only for this mount height;
- **the fallback:** the probe amplifier's ±10 V output through an ADC (an ADS1115, or on the
  RPi5 itself, which needs no RPi4).

If false short readings (wall echoes) ever show, try 16.7 Hz (`PERIOD_US` 60000).

## 6. Docs

- `wave_probe/README.md`, a short one: what the node does, its parameters, the line format, the
  zero, and `probe_bag_to_csv`. Link it from this sketch and from `rpi/README.md`'s
  *The probe Pi*.
- README, *Lab computers*: the RPi4 and what it runs.
- [TODO.md](TODO.md): list this sketch with the others, before gain model stage 1.

## Later

- **Air temperature measured, not set:** a DS18B20 on the same Arduino, as a fourth field. Until
  then, `AIR_TEMP_C` in `/etc/default/probe`; set it before the zero (0.5 mm per °C at 0.29 m).
- **Several probes:** one Arduino triggers them in turn, a `probe` field and `frame_id` per
  probe, one topic and one CSV column each. Needed for incident and reflected waves (gain
  sketch, *Later*).
- **`diagnostic_msgs`:** the clock fit, gaps and dropout share on `/diagnostics`, so the RPi5 or
  the web page can show the probe's state.
