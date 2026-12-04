# Homework: after the rig test of 2026-12-03

The rig test passed 36, 59 and 66 on the rig. It failed in two analysis tools on the laptop
(TODO 68, 69), and left one question about the gain table: today's 1.0 s control was 2–3 % below
it. Results and open items: [rig_test_2026-12-03.md](rig_test_2026-12-03.md).

**The next rig test (2026-12-04, [rig_test_2026-12-04.md](rig_test_2026-12-04.md)) is a quick
one:** the gain table's day-to-day check only. Calibrate WP1, zero the probe, play `check5.dat` twice with a probe bag each time, and compare
with 12-01 and 12-03 (open item 1). It needs no new code: the Pis stay on `4728d8e`, so the
0.6 s run plays 0.94, as on 12-03. Don't pull `30e5d70` onto the RPi5 before the gain runs.
`controller_fixes`' rig check ([controller_fixes_sketch.md](controller_fixes_sketch.md),
section 5) moves to a later rig day.

## Homework: code for tonight

Homework is code you write that the next rig test needs, or that can't change it: new files,
docs, tools that only run on the laptop, or work on a branch of its own that is merged after its
rig check. Today's plan, the 0.6 s gain and the 4300 rpm are in `30e5d70`. Commit tonight's
docs on `wave-probe` first (TODO.md, this file, `catman_bin_sketch.md` and
`rig_controller/test/data/TestOscillator.bin`), and start each branch from that commit.

### A. On `wave-probe` (laptop tools only)

| # | What | Sketch | Size | Why it can't change the rig test |
|---|---|---|---|---|
| A1 | ✓ done 2026-12-04, check passed. **TODO 70:** `transfer_function` reads catman's `.BIN`: `catman_bin.py`, new, and one line in `read_record()` | [catman_bin_sketch.md](catman_bin_sketch.md), *Changes* 1–3 | ~110 lines, the reader written out in the sketch and run on today's files; Claude writes the tests (8) and the docs | `transfer_function` runs only on the laptop. Its *Check* runs on `check5.BIN`, no rig needed |
| A2 | ✓ done 2026-12-04, check passed. **TODO 68 and 69, together:** `probe_bag_to_csv --played` writes a `file_time_s` column and keeps the bag before `file t0`; `transfer_function` skips the anchor search on such a record and starts the walk at the file time | [probe_file_time_sketch.md](probe_file_time_sketch.md), *Changes* 1–3 | ~45 lines in two files; Claude writes the tests (10) and the docs | Both tools run only on the laptop; nothing on the Pis changes. Its *Check* runs on today's data, no rig needed |

**A1 first.** Tomorrow's analysis uses it: two plays need two ASC exports without it, and with
it the gains come straight from the stick's `.BIN`. Its code is written out in the sketch and was
run today on the stick's four files, so it's the quickest to finish. **A2 next.** Tomorrow's
probe pass doesn't need it (`--offset-s 0` gives the same numbers); its check runs on today's
data. Both change `read_record()`: with A1 in, A2's `read_record()` returns
`(*read_catman_bin(path), None)` for a BIN, like the ASC (catman's time is its own).

### B. On branches, merged after their rig check

Each branch changes code that runs on the rig. Claude writes the tests for each.

| # | Branch | What | Sketch | Size |
|---|---|---|---|---|
| B1 | `controller_fixes` | **29–32 are coded** (`4c45298`, pushed; from `89ad9e4`). Left: rebase onto tonight's `wave-probe`; **56** (log when soft stop messages resume; see its 2026-12-03 note), **45** (one line after `Driver fault:`), **55** (units in `Drive status`); and 59's two cosmetic details in `play_dat`'s record (TODO 59), since the branch already edits `play_dat.py` | [controller_fixes_sketch.md](controller_fixes_sketch.md); [remaining_items_sketch.md](remaining_items_sketch.md), sections 56, 45, 55 | small each; its rig check (section 5) on a later rig day, not 12-04 |
| B2 | `go-to-position` | **Go to position**, steps 1–4: the action, the trapezoidal profile (a pure function next to `wave_math`), the actuator methods, the action server | [go_to_position_sketch.md](go_to_position_sketch.md) (from [TODO.md](TODO.md), *Go to position*) | large; step 2 alone (~60 lines) is a good first evening |
| B4 | `gain-model` | **Gain model, stage 0:** `transfer_function` also writes the raw error and the run's facts (change 1), and `gain_model.py`, a new offline tool that fits one smooth gain curve with error bars from all runs' outputs (change 2) | [gain_estimation_sketch.md](gain_estimation_sketch.md), *Changes* 1–2, *Check* 1 | medium |
| B5 | `drive-correction` | **Drive correction:** split `analyse` into `measured_run`, split `irregular_signal`, and `correct_drive.py`, new | [drive_correction_sketch.md](drive_correction_sketch.md), *Changes* 1–3 | large |
| B6 | `probe-clock` | **The probe's stamp creep:** a parameter (off by default) that logs the raw (`t_send`, arrival) pairs, and a script that replays `ClockFit` on them offline | [wave_probe_sketch.md](wave_probe_sketch.md), item 3 | small; an investigation |

**B1 and the RPi5's `oscillator.yaml`.** The RPi5's uncommitted edit (4300 rpm) is the one now
in `30e5d70`, and its stash is gone, so open item 4 is settled. Before the next `git pull` on the
RPi5, drop the local copy (`git checkout -- oscillator_bringup/config/oscillator.yaml`), or the
pull stops as it did this morning. `controller_fixes` adds `disable_timeout_ms: 3000` to the same
file, a few lines away: the rebase should merge it, but check the yaml after.

**B4, B5 and A2 all edit `transfer_function.py`'s `analyse`.** Do A2 first and rebase the
branches onto it. The B4 and B5 sketches were last checked against the code on 2026-11-18: have
Claude check them again before starting.

**Claude's, also safe tonight on `wave-probe`:** TODO 60 (move `test_driver`'s three checks into
`test_mapping`, delete the stub; driver tests only) and TODO 52 (`mgate_example` options and
install; a bench tool not used on the rig). Ask if you want them done.

**Not homework:** the rest of the gain table (0.6 s is 0.93 in `30e5d70`; whether the whole table
moves is decided after tomorrow's check, the plan's open item 1); 54 (code done, left: its check
on the oscillator rig); 19 (deferred until lilletanken and mclab have gateways); 46 and 50 (rig
work on the drive, yours to schedule now); 51 (with the experimenters); 53 (only if the gateway's
resends become a problem).

**Not yet, even on a branch:** rig-agnostic configuration (*Planned features*) collides with B1;
start it after B1 is merged. Gain model stages 1 and 2 build on B4. TODO 61 (split
`controller_node.cpp`) waits until B1 is merged; TODO 65 (ruff) touches every Python file, so it
goes last. The `<rig>_goal` topic and `MoveRig`'s `source`
([gain_estimation_sketch.md](gain_estimation_sketch.md), change 3) change the controller: after
B1.
