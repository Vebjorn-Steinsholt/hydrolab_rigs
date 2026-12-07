# Homework: after the rig test of 2026-12-04

The gain table holds: the probe puts the 1.0 s waves 1–2 % below it, steady to about 1 % between
days, and the 0.93 at 0.6 s is confirmed. WP1's day-to-day "changes" were its calibration: it is
curved, and on 2026-12-04 the plays ran 3 cm below the height it was calibrated at. Results:
[rig_test_2026-12-04.md](rig_tests/rig_test_2026-12-04.md).

**The next rig test (Monday 2026-12-07, [rig_test_2026-12-07.md](rig_tests/rig_test_2026-12-07.md)):**
deploy `wave-probe` to the RPi5 (0.93, 4300 rpm, the page's log); WP1 calibrated where it
measures, with the new procedure; one `check5.dat` with the probe. The pass: probe vs WP1 within
1 % at 1.0 s with no correction afterwards. `controller_fixes`' rig check waits until B1 is
merged.

## Homework: code before Monday

Homework is code you write that the next rig test needs, or that can't change it: new files,
docs, tools that only run on the laptop, or work on a branch of its own that is merged after its
rig check. Commit today's docs on `wave-probe` first (the two rig test files, TODO.md,
COMMISSIONING.md, this file, `probe_calibration_sketch.md`, `wave_probe_sketch.md`).

### A. On `wave-probe` (laptop tools only)

| # | What | Sketch | Size | Why it can't change the rig test |
|---|---|---|---|---|
| A1 | **TODO 72:** `probe_calibration`, WP1's static calibration from a catman record: finds the still steps, fits the slope, shows the curvature and the zero's drift | [probe_calibration_sketch.md](sketches/probe_calibration_sketch.md), *Changes* 1–2 | ~95 lines, written out in the sketch and run on 2026-12-04's two calibration records; Claude writes the tests (8) and the docs | Runs only on the laptop. Its *Check* runs on the stick's `cAL_probe412.bin` and `check_probe412.bin` (also in `~/wave_sessions/2026-12-04_check5`), no rig needed |

**A1 makes Monday's step 4 one command** instead of reading nine values off catman and fitting
them by hand. Not required: without it, step 4 is fitted by hand as on 2026-12-04.

### B. On branches, merged after their rig check

Each branch changes code that runs on the rig. Claude writes the tests for each.

| # | Branch | What | Sketch | Size |
|---|---|---|---|---|
| B1 | `controller_fixes` | **29–32 are coded** (`4c45298`, pushed; from `89ad9e4`). Left: rebase onto `wave-probe`; **56** (log when soft stop messages resume; see its 2026-12-03 note), **45** (one line after `Driver fault:`), **55** (units in `Drive status`); and 59's two cosmetic details in `play_dat`'s record (TODO 59), since the branch already edits `play_dat.py` | [controller_fixes_sketch.md](sketches/controller_fixes_sketch.md); [remaining_items_sketch.md](sketches/remaining_items_sketch.md), sections 56, 45, 55 | small each; its rig check (section 5) after it is merged, not Monday |
| B2 | `go-to-position` | **Go to position**, steps 1–4: the action, the trapezoidal profile (a pure function next to `wave_math`), the actuator methods, the action server | [go_to_position_sketch.md](sketches/go_to_position_sketch.md) (from [TODO.md](TODO.md), *Go to position*) | large; step 2 alone (~60 lines) is a good first evening |
| B4 | `gain-model` | **Gain model, stage 0:** `transfer_function` also writes the raw error and the run's facts (change 1), and `gain_model.py`, a new offline tool that fits one smooth gain curve with error bars from all runs' outputs (change 2) | [gain_estimation_sketch.md](sketches/gain_estimation_sketch.md), *Changes* 1–2, *Check* 1 | medium |
| B5 | `drive-correction` | **Drive correction:** split `analyse` into `measured_run`, split `irregular_signal`, and `correct_drive.py`, new | [drive_correction_sketch.md](sketches/drive_correction_sketch.md), *Changes* 1–3 | large |
| B6 | `probe-clock` | **The probe's stamp creep:** a parameter (off by default) that logs the raw (`t_send`, arrival) pairs, and a script that replays `ClockFit` on them offline | [wave_probe_sketch.md](sketches/wave_probe_sketch.md), item 3 | small; an investigation |

**B1 and `oscillator.yaml`.** The RPi5 is clean since 2026-12-04, so Monday's pull goes through.
`controller_fixes` adds `disable_timeout_ms: 3000` to `oscillator.yaml`, a few lines from the
4300 rpm of `30e5d70`: the rebase should merge it, but check the yaml after.

**B4 and B5 edit `transfer_function.py`'s `analyse`,** which the file-time change (TODO 68)
also edited: rebase the branches onto `wave-probe`. The B4 and B5 sketches were last checked against the code on 2026-11-18: have
Claude check them again before starting.

**Claude's, also safe before Monday on `wave-probe`:** TODO 60 (move `test_driver`'s three checks into
`test_mapping`, delete the stub; driver tests only) and TODO 52 (`mgate_example` options and
install; a bench tool not used on the rig). Ask if you want them done.

**Not homework:** the gain table (holds; a 1.5 % cut at 1.0 s is possible but not needed, yours to
decide; [rig_test_2026-12-04.md](rig_tests/rig_test_2026-12-04.md), open item 1); 73 (the shared folder on
the catman PC: setup at the rig); 54 (code done, left: its check
on the oscillator rig); 19 (deferred until lilletanken and mclab have gateways); 46 and 50 (rig
work on the drive, yours to schedule now); 51 (with the experimenters); 53 (only if the gateway's
resends become a problem).

**Not yet, even on a branch:** rig-agnostic configuration (*Planned features*) collides with B1;
start it after B1 is merged. Gain model stages 1 and 2 build on B4. TODO 61 (split
`controller_node.cpp`) waits until B1 is merged; TODO 65 (ruff) touches every Python file, so it
goes last. The `<rig>_goal` topic and `MoveRig`'s `source`
([gain_estimation_sketch.md](sketches/gain_estimation_sketch.md), change 3) change the controller: after
B1.
