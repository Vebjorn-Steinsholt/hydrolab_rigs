# Sketch: the ultrasonic wave probe (HC-SR04, Arduino, RPi4)

An HC-SR04 on an Arduino UNO R4 WiFi, read by `wave_probe_node` on an RPi4, publishes
`probe_range` and, after a zero, `surface_elevation` (η) in the rig's namespace. It is the probe
that stages 1 and 2 of [gain_estimation_sketch.md](gain_estimation_sketch.md) need. How to use
it: [wave_probe/README.md](../wave_probe/README.md).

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

**Status (2026-12-07):** items 1, 5 and 6 done; 2 coded, rig check left; 3 and 4 not started.
**Next:** item 2 on the RPi4 (TODO 77), then item 4 (TODO 78), then item 3 (TODO B6).

## What is left, in order

| # | What | Why now | Size |
|---|---|---|---|
| 1 | `probe_bag_to_csv` | The probe's bag into `transfer_function` with time 0 from `play_dat` | done: used end to end on 2026-12-03 and 12-04 |
| 2 | Run the probe as a service on the RPi4 | Today it is started by hand in a shell | coded (`9205cc9`); install and check on the RPi4: TODO 77 |
| 3 | The stamp creep | Phase (the gain sketch's *Later*) needs it; \|gain\| doesn't | investigation: TODO B6, after 77 and 78 |
| 4 | Checks left: latency floor, clocks, unplug, soak | Before the probe runs unattended | rig time: TODO 78 |
| 5 | Below 1.0 s and steep waves | Decide: WP1 there, or a correction | decided: WP1 below 1.0 s and steeper than 1/40 (from 12-01, 12-03, 12-04) |
| 6 | Docs | `wave_probe/README.md`; README *Lab computers*; TODO's sketch list | done (`89ad9e4`) |

## 1. `probe_bag_to_csv`

**Status (2026-12-07):** done. Coded (`wave_probe/src/probe_bag_to_csv.py`), installed and listed in
`package.xml`; 35 tests in `wave_probe/test/test_probe_bag_to_csv.py`, flake8 and pep257 clean.
Run on the check3 and check4 bags without `--played`: no gaps, zero 0.3432 / 0.3434 m, the same
rows as the one-off's `probe.csv` and within 0.01 mm of it except the first and last 0.5 s
(edge padding). Committed in `616cfa9`; used end to end on 2026-12-03 and 12-04.

**Checked** end to end with `--played` on 2026-12-03 and 12-04 (TODO 68, 69): with the
record's `file t0` as time 0, `transfer_function`'s anchor comes out near 0 (the drive's lag).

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

**Status (2026-12-02):** `rpi/probe.sh` (executable) and `rpi/probe@.service` written, and
`rpi/README.md` has *The probe Pi*. Uncommitted, not yet installed: the RPi4 still has the flat
rsynced copies, and the probe is started by hand for the rig test on 2026-12-03.

**Left:** install on the RPi4 after the rig test (below), then item 4's unplug check through
the unit.

**Decided:** the repo is cloned on the RPi4 as on the RPi5, and only the probe is built. The
unit, the rule and the README arrive with `git pull`, and `probe.sh` logs the commit as `run.sh`
does (TODO 59). The instance (`%i`) is the Pi's user (`WP`), as on the rig Pis; the rig's
namespace comes from `WAVEMAKER` in the env file, because on the RPi4 the user is not the
wavemaker's name.

Notes on the two files:

- `air_temp_c:=21` arrives as an int; the node already accepts that (`dynamic_typing`).
- `Restart=on-failure` and an `[Install]` section, unlike the rig units: the probe moves
  nothing, so starting at boot and restarting after a crash need no person.
- No `BindsTo=dev-wave_probe.device`: that would stop the unit on an unplug, and the node's own
  reopen already handles it (item 4, check 3).

### `/etc/default/probe` (on the RPi4, `sudoedit /etc/default/probe`)

```bash
# The same domain as /etc/default/wavemaker on the RPi5
ROS_DOMAIN_ID=1
WAVEMAKER=ladertanken
# AIR_TEMP_C left unset: the temperature changes from day to day, so it is set each
# session with `ros2 param set ... air_temp_c` before the zero (wave_probe/README.md)
```

### On the RPi4, once

```bash
# 1. Replace the flat copies with a clone (else colcon finds each package twice)
cd ~/ros_ws/src && rm -rf wave_probe wave_probe_interfaces
git clone https://github.com/Vebjorn-Steinsholt/hydrolab_rigs.git   # public: no key needed; on master
cd ~/ros_ws && rm -rf build/wave_probe* install/wave_probe*
colcon build --packages-select wave_probe_interfaces wave_probe

# 2. The unit
ls -l ~/ros_ws/src/hydrolab_rigs/rpi/probe.sh          # -rwxr-xr-x
sudoedit /etc/default/probe                             # as above
sudo systemctl enable chrony-wait.service               # so time-sync.target waits for chrony
sudo cp ~/ros_ws/src/hydrolab_rigs/rpi/probe@.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now probe@WP
journalctl -u probe@WP -f                               # the commit line, then the node's
ros2 topic hz /wavemakers/ladertanken/probe_range       # ~20 Hz
```

After that, a recording is only `ros2 bag record` (item 1); the zero is the same service call
as today. Stop the unit before running the node by hand (`sudo systemctl stop probe@WP`): two
nodes can't share `/dev/wave_probe`.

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

**2026-12-03/04, 0.6 s** (1/60, the probe beside WP1 at 3 m): probe / WP1 1.010 (12-03), 1.031
and 1.043 (12-04's two plays; 1.043–1.055 with WP1's slope at the plays' height). High, where
0.8 s read low (0.92) on 12-01, and 1–4 % apart between plays. So no per-period correction: below
1.0 s neither ratio is stable enough. Use WP1 there.

If false short readings (wall echoes) ever show, try 16.7 Hz (`PERIOD_US` 60000).

## 6. Docs

Done 2026-12-02 (uncommitted): [wave_probe/README.md](../wave_probe/README.md) (the node, its
parameters, the line format, the zero, `probe_bag_to_csv`), linked from `rpi/README.md`'s
*The probe Pi* and from README, *Lab computers* (the RPi4 and what it runs); TODO's sketch list
brought up to date.

## Later

- **Air temperature measured, not set:** a DS18B20 on the same Arduino, as a fourth field. Until
  then, `ros2 param set ... air_temp_c` each session before the zero, and again after a
  restart (0.5 mm per °C at 0.29 m).
- **Several probes:** one Arduino triggers them in turn, a `probe` field and `frame_id` per
  probe, one topic and one CSV column each. Needed for incident and reflected waves (gain
  sketch, *Later*).
- **`diagnostic_msgs`:** the clock fit, gaps and dropout share on `/diagnostics`, so the RPi5 or
  the web page can show the probe's state.
