# Homework: before the rig test on 2026-12-02

What to code on 2026-12-01, in order, and what to check on the rig the day after. Each item has
an up-to-date sketch (checked against the code on 2026-12-01). Background for today's results:
[COMMISSIONING.md](COMMISSIONING.md) (*Ladertanken*, the 2026-12-01 bullet) and the probe
sketch's *What it can do* ([wave_probe_sketch.md](wave_probe_sketch.md)).

## Code, in order

| # | What | Sketch | Why now | Size | Status (2026-12-02) |
|---|---|---|---|---|---|
| 1 | **TODO 36:** the soft stop is served while `on_activate` blocks | [controller_fixes_sketch.md](controller_fixes_sketch.md), section 1 | Safety; first in *Order of the sketches* and still open | 1 line + 1 gtest | Fix in, gtest in (uncommitted; fails without the fix); rig check |
| 2 | **TODO 66:** `play_dat` returns the flap to upright before the first goal; the controller logs every blend | [remaining_items_sketch.md](remaining_items_sketch.md), section 66 | After a service restart the first run otherwise starts 1 s late (check4) | ~20 lines + tests | Coded and tested (uncommitted); rig check |
| 3 | **TODO 59:** `play_dat` writes a record: commit, goal times and `file t0` | [remaining_items_sketch.md](remaining_items_sketch.md), section 59 | Shows which code played a file, and gives the probe export its time 0 | ~40 lines + tests | Coded and tested (uncommitted); README docs and rig check |
| 4 | **Probe bag → CSV** (`probe_bag_to_csv`) | [wave_probe_sketch.md](wave_probe_sketch.md), item 1 | The probe's bag goes into `transfer_function` without a one-off script or a manual `--offset-s` | ~200 lines, complete in the sketch | Coded and tested (35 tests, uncommitted); check3/check4 bags match the one-off; `--played` rig check |
| 5 | *If time:* **TODO 58:** run all tests automatically | [remaining_items_sketch.md](remaining_items_sketch.md), section 58 | The yaml change on 2026-12-01 broke 8 tests that were only run by hand | hook or CI | Done (uncommitted): pre-push hook, 408 tests in ~1 min; `colcon test` runs them too |
| 6 | *If time:* **TODO 67:** warn when `transfer_function`'s walk can lock one period off | [remaining_items_sketch.md](remaining_items_sketch.md), section 67 | Small, in `analyse()` | ~40 lines; tests written | Done (uncommitted): 37 tests pass; warns on check4, quiet on check3 |


## Before the rig

- [ ] Commit 1–4, push, then on the RPi5 (on `wave-probe`) pull, build and restart
      `wavemaker@ladertanken`; the pull also brings the yaml with 2.0 s = 1.29 (9fa45b7).
      `wave_probe` rsynced and built on the RPi4.
- [ ] Every shell on the RPi4: `source ~/ros_ws/install/setup.bash`.

## On the rig, 2026-12-02, in order

1. **Calibrate WP1** on its 1-cm holes, still water, at least 5 holes. If the m/V differs from
   0.0244 by more than 1 %, set the new value in catman and note it.
2. **36:** restart the service and press the soft stop during activation: it is logged at once,
   not when activation ends. Keep a hand on the hard E-stop until this has passed.
3. **66 and 59:** play a short file. The journal shows the upright call and no blend line; the
   record (`<file>_played_<time>.txt`) has the commit, one line per goal, and `file t0`.
4. **The probe end to end:** zero it over still water, start the bag on the RPi4 before the
   file, stop it with one Ctrl-C after; then on the laptop
   `probe_bag_to_csv <bag> -o probe.csv --played <record>` and `transfer_function` with no
   `--offset-s`.
5. **The file:** regular runs at **0.6 s** (the last unmeasured value in the table) and a repeat
   of **1.0 s** as a control, 1/60, at least 15 periods each, 60 s pauses.

Pass: 36 logs at once; run 0 starts on time (same lag as the others); the probe needs no
`--offset-s`; the 1.0 s repeat gives measured / table within 2 % of 1.00.

## Not before the rig

These change tools used on the rig, so they wait until after 2026-12-02:

- the `<rig>_goal` topic and `MoveRig`'s `source`
  ([gain_estimation_sketch.md](gain_estimation_sketch.md), change 3);
- gain model stage 0 and drive correction change 1, which edit `transfer_function`'s `analyse`
  ([gain_estimation_sketch.md](gain_estimation_sketch.md),
  [drive_correction_sketch.md](drive_correction_sketch.md)).
