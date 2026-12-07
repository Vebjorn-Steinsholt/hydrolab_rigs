# TODO

What to do next, for all rigs. Each open item says who does it, where, the next action, and how
to tell it is done; nothing else. Why an item exists and what was done on the way are in git,
the [rig tests](rig_tests/README.md), [COMMISSIONING.md](COMMISSIONING.md) and the
[sketches](sketches/README.md). A finished item leaves the list the day it is done, with one line
in [Done](#done).

- **Yours** / **Claude's**: who writes it (Claude: tests, docs, fakes, `rig_web`, `bridge_node`,
  `mgate_example`). **Laptop** / **rig**: where it is done.
- **Next:** the one thing to do now. **Then:** what follows, once Next is done. **Done when:**
  the test that closes the item.
- Item numbers are shared with COMMISSIONING.md; **C** marks an item kept there. An item whose
  code is done is named after what is left, e.g. *Rig check:*.
- Order: the next rig test first, then by what the item does for the whole system: safety, what
  runs is what was tested, the measurement chain, maintainability, features. Within a tier, rig
  checks of finished code come before new code.

---

## Before the next rig test (2026-12-07, today)

The code and checks the next rig test needs (homework). Plan and blanks:
[rig_test_2026-12-07.md](rig_tests/rig_test_2026-12-07.md). The pass: probe vs WP1 within 1 % at
1.0 s, with no correction afterwards.

- [ ] **72. Rig: WP1's calibration with `probe_calibration`.** (yours; rig)
  **Next:** the rig test's step 4: record `wp1_cal.bin`, then `ros2 run rig_controller
  probe_calibration wp1_cal.bin --heights-cm 0,1,2,3,4,5,6,3`.
  **Then:** retire [probe_calibration_sketch.md](sketches/probe_calibration_sketch.md).
  **Done when:** 8 steps, largest residual ≤ 0.3 mm, drift at +3.0 cm ≤ 0.2 mm.
- [ ] **Fill in the results of 2026-12-07.** (Claude's, from your numbers)
  **Next:** the blanks of [rig_test_2026-12-07.md](rig_tests/rig_test_2026-12-07.md) and its row
  in [rig_tests/README.md](rig_tests/README.md).
  **Then:** if probe vs WP1 passes, WP1's procedure (3 cm above the middle hole down to 3 cm
  below, back to the middle, left there) into COMMISSIONING.md, *Ladertanken*, with the slope,
  height and water temperature; then 74. If it fails: compare `wp1_cal.bin`'s still water with
  the plays' (the records' headers) before anything else.

---

## P1. Safety: stopping, and staying stopped

- [ ] **C34. Spring ropes and balance.** (yours; rig)
  **Next:** inspect the ropes (frayed when last inspected), replace if worn; set the tension for
  1.0 m.
  **Done when:** IndraWorks shows motor torque near 0 with the flap held upright at 1.0 m.
- [ ] **C9 + C10 + C11. Stops while moving, flap connected.** (yours, with the mechanic; rig)
  **Next:** one session:
  1. cancel as the paddle passes the middle at full speed (C9);
  2. the emergency stop mid-wave (C10, C11);
  3. the MGate's Ethernet cable pulled mid-wave (C10; C5's 500 ms fault timeout must switch the
     drive off);
  4. the Pi's cable pulled mid-wave;
  5. which way the flap moves for a positive command (C3), on video.

  **Done when:** each stops without moving back, the journal names the cause (`Driver fault:` or
  the soft stop), a service restart recovers, and each is recorded in COMMISSIONING.md.
- [ ] **C1. Narrow the ladertanken limits.** (yours; laptop)
  **Next:** compute the largest lab wave's angle and peak speed with today's gain table.
  **Then:** `min/max_position_deg` = that + 10–20 %, `max_velocity_rpm` = 1.2 × the peak speed,
  in `wavemakers.yaml`; then close C33 (the table is confirmed, 12-01 and 12-04).
  **Done when:** `play_dat <largest wave>.dat ladertanken --dry-run` passes, and the same wave
  25 % higher is refused. T4 keeps it so.
- [ ] **C15. Drive and gateway parameters backed up in the repository.** (yours; laptop)
  **Next:** the drives' `.par` files from the stick (2026-11-06) into `MGATE_config_backup/` (or
  a sibling folder), dated, with the zero and limits next to them. Export fresh ones if the
  stick's are older than the last change: the wavemaker's, and the vertical drive's with
  S-0-0193 and Test 7's speed settings.
  **Done when:** the `.par` files and their date are in the repository, not only on the stick.
- [ ] **Vertical oscillator: the stop settings.** (yours; rig) COMMISSIONING.md, *Vertical
  oscillator*, *Open*.
  **Next:** decide each, and write it into COMMISSIONING.md:
  1. **S-0-0349 = 0.1 m/s³ (Drive Halt jerk):** measure the stopping distance with one
     `systemctl stop` during 10 mm at 2 s; then 0, or a higher value. Until then: don't stop the
     service during fast runs.
  2. **P-0-4088 = 0x002A** (a bus failure is only a warning, the last command is kept): 0x0028
     proposed, an error as on the wavemaker, which the controller's fault path relies on.
  3. **Brake under load:** the slide must not drop at mid-height, with the load and water.
  4. **The soft stop button within reach** of the vertical rig.

  **Done when:** each is decided and recorded, and the stopping distance is measured.

---

## P2. What runs is what was tested

- [ ] **74. One deploy branch: `master`.** (yours; laptop and both Pis) After 2026-12-07 passes.
  **Next:**
  1. merge `wave-probe` into `master` (`master`'s one extra commit, `a90883d`, is already in
     `wave-probe`), and switch both Pis to `master`;
  2. delete the merged branches: `bugfix-items-20-25`, `feat-transfer-function`,
     `feat-vertical-oscillator`, `feat/wave-generation`;
  3. from then on, branches merge into `master` after their rig check, and the Pis pull only
     `master`.

  **Done when:** S2 and S5 pass.
- [ ] **75. Gate the C++ too.** (yours, or Claude's if you say; laptop)
  **Next:** in `.githooks/pre-push`, when the push changes a `.cpp`, `.hpp` or
  `CMakeLists.txt`: `colcon build` and `colcon test` for `rig_controller`, `mgate5101_driver`
  and `linmot_serial_driver`, then `colcon test-result`.
  **Then:** CI on GitHub ([remaining_items_sketch.md](sketches/remaining_items_sketch.md), *58,
  later: CI*) only once someone else pushes.
  **Done when:** a push with a deliberately failing gtest is refused.
- [ ] **B1. `controller_fixes`: 56, 55, 45, then merge and the rig check.** (yours, Claude's
  tests; laptop, then rig) 29–32 are on the branch, rebased onto `wave-probe` (`1245f3e`).
  **Next:** from [remaining_items_sketch.md](sketches/remaining_items_sketch.md): 56 (log when
  soft stop messages resume), 55 (units in `Drive status`), 45 (one line after `Driver fault:`,
  option (b)); and 59's two details in `play_dat`'s record: the `limits` line's float noise
  (`0.11357500000000001` → `0.11358`) and `upright upright at`.
  **Then:** merge after 74; [controller_fixes_sketch.md](sketches/controller_fixes_sketch.md),
  section 5, on the rig (its step 3 also measures the time 29 bounds).
  **Done when:** the gtests pass (75) and section 5 passes.
- [ ] **56. Rig: where the soft stop gap after start comes from.** (yours; rig, with B1's rig
  check) `No Soft stop message received` 0.88 s after start in 1 of 3 restarts on 2026-12-03.
  **Next:** with B1's resume log in, ten restarts while `ros2 bag record .../soft_stop` runs.
  **Then:** decide the fix.
  **Done when:** the bag shows whether the gap is in the publisher (gap in the bag) or the
  controller (no gap in the bag).
- [ ] **80. Decide: does `run.sh` refuse a `-dirty` tree?** (yours)
  **Next:** decide. The RPi5 ran `4728d8e-dirty` on 2026-12-03; `WATER_DEPTH` and the oscillator
  centre (54) already keep per-session values out of tracked files.
  **Done when:** decided; if yes, `test_oscillator_centre.py`'s `run.sh` test covers the refusal.
- [ ] **54. Rig check: the oscillator's centre from `/etc/default/oscillator`.** (yours; rig)
  **Next:** [oscillator_centre_sketch.md](sketches/oscillator_centre_sketch.md), *Check on the
  rig*.
  **Then:** retire the sketch.
  **Done when:** the check passes.

---

## P3. The measurement chain

- [ ] **73. A shared folder on the catman PC for bags and `.bin` records.** (yours at the rig;
  Claude's docs)
  **Next:** share a folder on the catman PC (admin rights: yes). catman saves locally and the
  `.bin` is copied there after each run; each Pi copies its bags there after the session (`cifs`
  or `rsync`); the laptop reads from there.
  **Done when:** one session's `.bin` and bags reach the laptop through the share alone, and the
  setup is in [windows/README.md](windows/README.md).
- [ ] **77. Rig check: the probe as a service on the RPi4.** (yours; rig)
  **Next:** install `probe@.service` and `probe.sh` on the RPi4
  ([wave_probe_sketch.md](sketches/wave_probe_sketch.md), item 2), then reboot it.
  **Done when:** after the reboot, `surface_elevation` publishes at 20 Hz in
  `/wavemakers/ladertanken` with no shell open.
- [ ] **78. The probe's checks before it runs unattended.** (yours; rig)
  **Next:** [wave_probe_sketch.md](sketches/wave_probe_sketch.md), item 4: unplug and reset
  (with the service), an hour's soak, the clocks over 1 h, the latency floor (`gpiomon`).
  **Done when:** each passes as written there.
- [ ] **B6. The probe's stamp creep (~0.1 ms/min, on one clock).** (yours; laptop) After 77 and
  78. Needed for phase, not for the gain.
  **Next:** log the raw (`t_send`, arrival) pairs behind a parameter that is off by default, and
  replay `ClockFit` offline ([wave_probe_sketch.md](sketches/wave_probe_sketch.md), item 3).
- [ ] **Record the probe's limits where it is used.** (Claude's)
  **Next:** below 1.0 s and steeper than 1/40, use WP1: into
  [wave_probe/README.md](wave_probe/README.md).
- [ ] **43's leftover.** Only if the 2026-11-13 and 11-17 analyses are used again: rescale them
  with `--probe-scale 1.066`.

---

## P4. Maintainability

- [ ] **76. Docs: a links test.** (Claude's; laptop)
  **Next:** T9.
  **Done when:** T9 passes in the hook.
- [ ] **61. Split `controller_node.cpp`.** (yours; laptop) After B1.
  **Next:** lifecycle, goal execution, and soft stop / fault handling into their own files, with
  no change in behaviour ([remaining_items_sketch.md](sketches/remaining_items_sketch.md), 61).
  **Done when:** the gtests pass unchanged (75).
- [ ] **65. Lint the Python.** (yours; laptop) Last: it touches every Python file, so after B1
  and the open branches.
  **Next:** `ruff` with `E,F,W,I,B`, line length 100
  ([remaining_items_sketch.md](sketches/remaining_items_sketch.md), 65); fix the first run in one
  commit.
  **Then:** add it to the hook.
- [ ] **60. `test_driver`: its three checks into `test_mapping`, the stub deleted.** (Claude's;
  laptop) [remaining_items_sketch.md](sketches/remaining_items_sketch.md), 60.
- [ ] **Rig-agnostic configuration.** (yours; laptop, then rig) After B1. What 19 and the
  carriage wait for: without it each new rig copies a launch file.
  **Next:** [rig_agnostic_config_sketch.md](sketches/rig_agnostic_config_sketch.md), step 1
  (motion model).
- [ ] **71. Split `rig_controller` into more packages.** (yours; laptop) After 61 and the
  rig-agnostic configuration. [package_split_sketch.md](sketches/package_split_sketch.md).

---

## P5. Features and rig-dependent work

- [ ] **79 (B4). Gain model, stage 0.** (yours, Claude's tests; laptop) First in this tier: it
  turns every probe run into a check of the table.
  **Next:** Claude checks [gain_estimation_sketch.md](sketches/gain_estimation_sketch.md)
  against today's `transfer_function` (written 2026-11-18; 68–70 changed `analyse`).
  **Then:** *Changes* 1–2 on branch `gain-model`. Stages 1–2 and the sketch's change 3
  (`<rig>_goal`, `MoveRig`'s `source`) after B1.
  **Done when:** the sketch's *Check* 1 reproduces the 2026-12-01 table within its error bars.
- [ ] **B2. Go to position, steps 1–4.** (yours, Claude's tests; laptop) No rig needs it before
  the sloshing rig or the carriage (2027).
  **Next:** step 2, the trapezoid (a pure function, ~60 lines)
  ([go_to_position_sketch.md](sketches/go_to_position_sketch.md)), on branch `go-to-position`
  from `master` after 74.
- [ ] **B5. Drive correction.** (yours; laptop) After 79; uses its model as Ĥ.
  **Next:** Claude checks [drive_correction_sketch.md](sketches/drive_correction_sketch.md)
  against today's code (written 2026-11-18).
- [ ] **46 + 51. Vertical oscillator: with the load, and the experimenters' values.** (yours,
  with the experimenters; rig) Decided 2026-12-02: no gain table; record the measured motion
  with every run.
  **Next:** ask the experimenters for the fastest goal (π × stroke / period) and the strokes at
  short periods.
  **Then:** lower `max_velocity_rpm` to 1.2 × that if well below 0.4 m/s; set
  `max_goal_acceleration_mps2` and `min_period_s` once the loaded tests show the limits. The
  operating mode (0x000B) is the only fix for the stroke loss: yours to try (COMMISSIONING.md,
  *Vertical oscillator*, *Open*).
- [ ] **49. The page's heartbeat margin.** (yours or Claude's; Pi) Probably closes with no code.
  **Next:** `journalctl -u wavemaker@ladertanken -u oscillator@ladertanken --since 2026-11-11 |
  grep 'No page acknowledged'`; and 57's browser check at the same time (start and stop a wave
  from the page, no gaps).
  **Done when:** no gaps over 0.5 s (keep 1.5 s, close), or decided per
  [remaining_items_sketch.md](sketches/remaining_items_sketch.md), 49.
- [ ] **Trigger output.** (yours)
  **Next:** ask the lab's acquisition what it needs
  ([trigger_output_sketch.md](sketches/trigger_output_sketch.md)).
- [ ] **19. Linear drives (lilletanken, mclab): set their units.** Waits for their gateways and
  the rig-agnostic configuration. [remaining_items_sketch.md](sketches/remaining_items_sketch.md),
  19.
- [ ] **50. Sloshing oscillator on the ladertanken Pi: the last check.** (rig) 2027, when the
  sloshing rig is connected. Steps: `git show 97e32cf:TODO.md`, item 50.
- [ ] **52. `mgate_example`: `--step`, `--speed`, `--min`/`--max`; install it.** (Claude's;
  optional) [remaining_items_sketch.md](sketches/remaining_items_sketch.md), 52.
- [ ] **53. One shared gateway connection for both ladertanken drives.** Only if the gateway's
  own resends become a problem. Remedies in order: `git show 97e32cf:TODO.md`, item 53.

---

## Status tests

What to run to know where the whole system stands. S1–S5 need no rig and take a few minutes;
run them before each rig day and after each merge.

| # | Where | Determines | Command | Pass |
|---|---|---|---|---|
| S1 | laptop | the Python | `python3 -m pytest -q -p no:cacheprovider rig_controller/test rig_web/test wave_probe/test` | all pass (440 on 2026-12-07) |
| S2 | laptop | the C++ | `cd ~/ros_ws && colcon build --packages-up-to rig_controller && colcon test --packages-select rig_controller mgate5101_driver linmot_serial_driver && colcon test-result --verbose` | `0 errors, 0 failures` |
| S3 | laptop | branches | `git branch -a --no-merged master` | only branches with an open item here (B1, B2, B4–B6, `feat-carriage` if kept) |
| S4 | laptop | the analysis chain, end to end | `transfer_function` on `~/wave_sessions/2026-12-04_check5` (both instruments, play a) with today's code | WP1 1.003 / probe 0.983 at 1.0 s, as recorded in [rig_test_2026-12-04.md](rig_tests/rig_test_2026-12-04.md) |
| S5 | both Pis | what is deployed | `git -C ~/ros_ws/src/hydrolab_rigs describe --always --dirty --exclude='*'` and `git status -s` | the commit on `master` that passed S1–S2, not `-dirty`, no stash |
| S6 | RPi5 | the journal since the last check | `journalctl -u wavemaker@ladertanken -u oscillator@ladertanken --since <date> \| grep -E 'No Soft stop\|No page acknowledged\|Driver fault\|ERROR'` | each line explained by an item above |
| S7 | RPi4 | the probe | `systemctl status probe@…`, `ros2 topic hz .../surface_elevation`, `chronyc tracking` | 20 Hz; offset below 1 ms |
| S8 | rig | the gain table, each rig day | the 1.0 s control of `check5.dat` with the probe | measured / table 0.98–1.02 on both instruments; probe vs WP1 within 1 % |

S8's results so far: 12-01 0.993, 12-03 0.978 (probe), 12-04 0.984 (probe). Keep adding to this
list (79 will read it).

## Tests to add

New tests that would catch the problems of the last two months earlier. Claude's unless marked.

| # | Test | Catches | Where |
|---|---|---|---|
| T1 | The gtests in the pre-push hook (75) | a C++ change that breaks the controller, reaching a Pi | `.githooks/pre-push` (yours) |
| T2 | **Recorded-data regression:** a trimmed fixture from 2026-12-04 (WP1, `WM_Position` and the probe CSV around the 1.0 s run, a few hundred kB) and its `.dat`; `transfer_function` must give 1.003 and 0.983 within 0.2 % | analysis changes that move the gain (68, 69, 70 all touched `analyse`; B4 and B5 will) | `rig_controller/test/test_transfer_function.py`, `test/data/` |
| T3 | **Full stack on fakes:** launch the wavemaker's nodes with `FakeMGate`, play a two-run `.dat` with `play_dat`, check both goals `SUCCEEDED` and the record's commit, `file t0`, `sent` | the launch files, lifecycle manager, bridge and `play_dat` together, today only tested one at a time | a launch test in `rig_controller/test/` |
| T4 | **Limits against the lab's waves:** the largest lab wave with the current gain table and geometry must fit the yaml's limits with 10–20 % margin, and not more | a gain-table edit that pushes the largest wave past the limits, or limits left wide after C1 | `rig_controller/test/test_rig_limits.py` |
| T5 | **Restart loop on the Pi:** a script that restarts `wavemaker@ladertanken` N times and counts `No Soft stop`, `Driver fault` and activation failures | 56 and start-up races, with numbers instead of "1 in 3" | `rpi/restart_check.sh` (new) |
| T6 | **Fault injection, each term** (rig): the MGate cable out mid-wave, the emergency stop mid-wave | regressions in the fault path after B1 and 61 | COMMISSIONING.md, a *Procedures* step |
| T7 | **Config consistency:** every `*.yaml` the launch files load parses, every key the controller declares is known, and the rename table catches the old names | a yaml typo found only at configure on the Pi | `rig_controller/test/` |
| T8 | `probe_calibration` on the two 2026-12-04 records (72's tests) | the curvature and zero drift that misled 12-04 | `rig_controller/test/test_probe_calibration.py` |
| T9 | **Docs links:** every relative link in a `.md` resolves, and every TODO item number cited in a sketch exists here or in COMMISSIONING.md | links to retired sketches and removed items (76) | a small pytest in the hook |

## Done

Newest first; the item's full text is in the commit named, or in `git show 97e32cf:TODO.md` for
items removed on 2026-12-07.

- **2026-12-07:** TODO laid out as next action and done-when only; homework.md folded into
  *Before the next rig test*; the *Planned features* designs moved into sketches. 76's other
  parts: `rig_tests/` and `sketches/` folders (`0f2def1`), sketch status lines, retired sketches.
  B1's rebase onto `wave-probe` (`1245f3e`). 72's tool, tests and docs (`80f4ed1`, lint
  `f790b18`).
- **2026-12-07, removed from the list when it was reprioritised:** 36 (soft stop during
  activation, rig 12-03), 43 (gain table and timeline, 12-01; leftover in P3), 57 (cross-origin
  POSTs; its browser check is in 49), 58 (pre-push hook; the C++ gate is 75), 59 (commit in each
  record, rig 12-03; two details in B1), 66 (upright before the first file goal, rig 12-03), 67
  (walk warning), 68 and 69 (probe CSV on the file's time, 12-04), 70 (catman `.BIN`, 12-04).
