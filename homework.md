# Homework: before the rig test on 2026-12-03

The rig test planned for 2026-12-02 moves to 2026-12-03. The code it tests is done (2026-12-02:
TODO 36, 59, 66, 58, 67 and `probe_bag_to_csv`, all tested, 413 Python tests and 55 gtests). Background:
[COMMISSIONING.md](COMMISSIONING.md) (*Ladertanken*, the 2026-12-01 bullet) and the probe
sketch's *What it can do* ([wave_probe_sketch.md](wave_probe_sketch.md)).

## Homework: code for tonight

Homework is code you write that the rig test needs, or that can't change it: new files, docs,
tools that only read data, or work on a branch of its own that is merged after the rig test has
passed. Nothing on the rig needs new code. Commit today's work on `wave-probe` first (*Before
the rig*, step 1), and start each branch from that commit.

### A. On `wave-probe` (safe to deploy tomorrow)

| # | What | Sketch | Size | Why it can't change the rig test |
|---|---|---|---|---|
| A1 | ~~**The probe as a service on the RPi4:** `rpi/probe.sh`, `rpi/probe@.service`~~ Done 2026-12-02 (uncommitted) | [wave_probe_sketch.md](wave_probe_sketch.md), item 2 | 2 files + README | New files; install them on the RPi4 after the rig, and start the probe by hand tomorrow |
| A2 | ~~**Docs:**~~ Done 2026-12-02 (uncommitted): TODO 59 (README *Check and play*: the `play_dat` record; rpi/README: `run.sh` logs the commit) and ~~`wave_probe/README.md`~~ (done 2026-12-02) | [remaining_items_sketch.md](remaining_items_sketch.md), section 59, *Docs*; [wave_probe_sketch.md](wave_probe_sketch.md), item 6 | ~15 + ~40 lines | Docs only |
| A3 | ~~**TODO 64, leftovers:**~~ Done 2026-12-02 (uncommitted): `rmdir carriage_bringup/launch carriage_bringup`; drop the `OPPSTART.md` and `drivers/mgate5101_driver/compile_commands.json` lines from `.gitignore` | [remaining_items_sketch.md](remaining_items_sketch.md), section 62–65 | 3 lines | No code |
| A4 | ~~**`stroke_gain`**~~ Dropped 2026-12-02, with B3. The oscillators' stroke gain tool: per run, the harmonic fit of setpoint and position from a bag, and the table to paste | [oscillator_gain_sketch.md](oscillator_gain_sketch.md), *Part C* | a new script; Claude writes the tests (synthetic bag) | A new tool; it reads bags and changes nothing that runs |
| A5 | ~~**TODO 62, 63, docs:**~~ Done 2026-12-02 (uncommitted): one sentence in TODO's intro (sketches name the function or block; line numbers are hints with their commit), and a table in README *Contents* with one line per doc and who it's for | [remaining_items_sketch.md](remaining_items_sketch.md), section 62–65 | ~20 lines | Docs only |

### B. On branches, merged after the rig test

Each branch changes code that runs on the rig, so it stays off `wave-probe` until the rig test
has passed. B4 and B5 both edit `transfer_function.py`'s `analyse`: do B4 first (smaller), then rebase B5.
Claude writes the tests for each. The B4 and B5 sketches were last checked against the code on
2026-11-18, before 67 and the WP1 recalibration: have Claude check them again before starting.

| # | Branch | What | Sketch | Size |
|---|---|---|---|---|
| B1 | `controller_fixes` | ~~**TODO 29** (`disable()` timeout), **30** (travel limits always declared), **31, 32** (bridge details, clean-up)~~ Done 2026-12-02 (uncommitted): controller_fixes_sketch sections 2–4, with their gtests; 518 tests pass. Left: **56** (log when soft stop messages resume), **45** (one line after `Driver fault:`), **55** (units in `Drive status`) | [controller_fixes_sketch.md](controller_fixes_sketch.md), sections 2–4; [remaining_items_sketch.md](remaining_items_sketch.md), sections 56, 45, 55 | small each, ~80 lines in all; needs its own rig check (controller_fixes_sketch section 5) |
| B2 | `go-to-position` | **Go to position**, steps 1–4: the action, the trapezoidal profile (a pure function next to `wave_math`), the actuator methods, the action server | [TODO.md](TODO.md), *Planned features*, *Go to position* | large; step 2 alone (~60 lines) is a good first evening |
| B3 | ~~`oscillator-gain`~~ | **Dropped 2026-12-02:** the student accepts that the slide moves less than asked at short periods; a table would raise the commanded strokes and speeds, so some of their runs would be refused. Was: **Oscillator gain table**, Part A (rename `wavemaker_transfer_gain*` to `transfer_gain*`) and Part B (the table for oscillators) | [oscillator_gain_sketch.md](oscillator_gain_sketch.md), *Part A*, *Part B* | medium; Part A renames yaml keys, so the Pis' yaml changes with the merge |
| B4 | `gain-model` | **Gain model, stage 0:** `transfer_function` also writes the raw error and the run's facts (change 1), and `gain_model.py`, a new offline tool that fits one smooth gain curve with error bars from all runs' outputs (change 2). Check: stage 0 on item38 run 3, 2026-11-17 and 2026-12-01 | [gain_estimation_sketch.md](gain_estimation_sketch.md), *Changes* 1–2, *Check* 1 | medium; `gain_model.py` is new, change 1 is ~10 lines |
| B5 | `drive-correction` | **Drive correction:** split `analyse` into `measured_run` (change 1), split `irregular_signal` so the spectrum is available, with `generate_waves`' output unchanged (change 2), and `correct_drive.py`, new (change 3). Its first check is offline, on 2026-11-17 and 2026-11-18 runs | [drive_correction_sketch.md](drive_correction_sketch.md), *Changes* 1–3, *Check* 1 | large; changes 1 and 2 are refactors the existing tests guard |
| B6 | `probe-clock` | **The probe's stamp creep:** a parameter (off by default) that logs the raw (`t_send`, arrival) pairs, and a script that replays `ClockFit` on them offline. Record with it after the rig | [wave_probe_sketch.md](wave_probe_sketch.md), item 3 | small; an investigation, the fix follows from it |

**Claude's, also safe tonight on `wave-probe`:** TODO 60 (move `test_driver`'s three checks
into `test_mapping`, delete the stub; driver tests only) and TODO 52 (`mgate_example` options
and install; a bench tool not used on the rig). Ask if you want them done.

**Checked in [TODO.md](TODO.md), not homework:** 36, 59, 66 (code done, rig checks tomorrow);
54 (code done, left: its check on the oscillator rig); 19 (deferred until lilletanken and mclab
have gateways); 46, 50, 51 (rig work with the drive's owner or the experimenters); 53 (only if
the gateway's resends become a problem); *Trigger output* (open questions first: what the
acquisition needs).

**Not yet, even on a branch:** rig-agnostic configuration (*Planned features*) touches the
controller, the bridge, the launch files, `run.sh` and `rig_web` at once, so it would collide
with B1; start it after it is merged. Gain model stages 1 and 2 (`probe_gain`, live)
build on B4. TODO 61 (split `controller_node.cpp`) waits until B1 is merged; TODO 65 (ruff)
touches every Python file, so it goes last. TODO 49 needs no code yet: first the journal check
in its section. The probe sketch's item 5 is a decision (WP1 below 1.0 s, or a correction, or
an ADC), not code, and its *Later* list (DS18B20, several probes, `/diagnostics`) waits for
need.

## Before the rig, in order

1. **Commit and push** everything from 2026-12-02 (31 files; the pre-push hook runs the Python
   tests, ~1 min), before tonight's homework, so the deploy is pinned to tested code.
2. **`check5.dat`**, the file for rig step 5 (below).
3. **Deploy:** RPi5 on `wave-probe`: pull, build, restart `wavemaker@ladertanken` (the pull
   also brings the yaml with 2.0 s = 1.29). RPi4: rsync and build `wave_probe`.

**`check5.dat`:** 0.6 s goes first, so it is the run `transfer_function` anchors on.
With 66 in, run 0 should start on time; if it doesn't, 67's warning says so.

```bash
mkdir -p ~/wave_sessions/2026-12-03_check5 && cd ~/wave_sessions/2026-12-03_check5
cat > matrix.csv <<'EOF'
kind,period_s,height_m,steepness,n_periods,hs_m,tp_s,gamma,duration_s,seed,n_ramp,pause_s
regular,0.6,,1/60,30,,,,,,3,60
regular,1.0,,1/60,15,,,,,,3,60
EOF
ros2 run rig_controller generate_waves ladertanken matrix.csv -o check5
```

Then `ros2 run rig_controller play_dat check5.dat ladertanken --dry-run` on the RPi5 before
playing it.

**Every shell on the RPi4:** `source ~/ros_ws/install/setup.bash`.

## On the rig, 2026-12-03, in order

1. **Calibrate WP1** on its 1-cm holes, still water, at least 5 holes. If the m/V differs from
   0.0244 by more than 1 %, set the new value in catman and note it. This is the first repeat
   of the calibration: note the slope either way, it shows how stable WP1 is between days.
2. **36:** restart the service and press the soft stop during activation: it is logged at once,
   not when activation ends. Keep a hand on the hard E-stop until this has passed.
3. **66 and 59:** play a short file. The journal shows the upright call and no blend line; the
   record (`<file>_played_<time>.txt`) has the commit, one line per goal, and `file t0`.
4. **The probe end to end:** zero it over still water, start the bag on the RPi4 before the
   file, stop it with one Ctrl-C after; then on the laptop
   `probe_bag_to_csv <bag> -o probe.csv --played <record>` and `transfer_function` with no
   `--offset-s` (commands in [wave_probe_sketch.md](wave_probe_sketch.md), item 1).
5. **`check5.dat`:** 0.6 s (the last unmeasured value in the gain table) and 1.0 s as a
   control. Record WP1 and the stroke in catman, and the probe's bag as in step 4.

Pass:
- 36 logs at once;
- run 0 starts on time (same lag as the others; no 67 warning);
- the probe needs no `--offset-s`;
- the 1.0 s repeat gives measured / table within 2 % of 1.00 (2026-12-01: 0.993).

After the rig: put the measured 0.6 s gain in the yaml (now 0.94, an estimate), and tick 36,
59 and 66 in [TODO.md](TODO.md).

## Not before the rig

These change tools used on the rig, so they wait until after 2026-12-03:

- the `<rig>_goal` topic and `MoveRig`'s `source`
  ([gain_estimation_sketch.md](gain_estimation_sketch.md), change 3);
- gain model stage 0 and drive correction change 1, which edit `transfer_function`'s `analyse`
  ([gain_estimation_sketch.md](gain_estimation_sketch.md),
  [drive_correction_sketch.md](drive_correction_sketch.md)).
