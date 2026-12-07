# TODO

Open software and rig work for all rigs, **ordered by what it does for the system as a whole**
(reprioritised 2026-12-07). Physical checks on the wavemaker are in
[COMMISSIONING.md](COMMISSIONING.md); the checks before each lab session are in
[STARTUP.md](STARTUP.md); the designs for features not started are in
[Planned features](#planned-features-all-rigs) at the end.

Item numbers are shared with [COMMISSIONING.md](COMMISSIONING.md) (numbering restarted on
2026-10-06), so "item 33" means the same in both files. **C** before a number marks an item kept in
COMMISSIONING.md. New items from this reprioritisation start at 74. Each item's history up to
2026-12-07 is in `git show 97e32cf:TODO.md`; this file lists only what to do and how to tell it is
done.

- **(rig)** needs the real rig; **(laptop)** needs no rig. **Yours** / **Claude's**: who writes
  it (Claude: tests, docs, fakes, `rig_web`, `bridge_node`, `mgate_example`).
- **Done when** is the test that closes the item. The status tests for the whole system are in
  [Status tests](#status-tests); proposed new tests in [Tests to add](#tests-to-add).
- Paths are relative to the repository root. Sketches name the function or block each change
  goes in; line numbers are hints with their commit.

## How the order was set

1. **Safety:** anything that decides whether the rig stops, and stays stopped, when something
   goes wrong.
2. **What runs is what was tested:** the code on the Pis is a known commit, from one branch,
   that passed every test.
3. **Measurement chain:** the numbers the gain table, the students and the analyses rest on.
4. **Maintainability:** what makes the next change cheaper or safer.
5. **Features:** new capability, in order of how many runs or rigs it helps.

Within a tier, rig checks that are already coded come before new code: they turn work already
done into something usable.

## Sketches

| Sketch | Items | What to do with the sketch |
|---|---|---|
| [probe_calibration_sketch.md](probe_calibration_sketch.md) | 72 | Coded; retire after today's `wp1_cal.bin` |
| [controller_fixes_sketch.md](controller_fixes_sketch.md) | 29–32 (coded on `controller_fixes`, `4c45298`) | Status line: 29–32 coded, 36 done. Retire after B1's rig check (section 5) |
| [remaining_items_sketch.md](remaining_items_sketch.md) | 19, 45, 49, 52, 55, 56, 60, 61, 65 | Drop the done sections (57, 58, 59, 62–64, 66, 67); update the status line |
| [oscillator_centre_sketch.md](oscillator_centre_sketch.md) | 54 | Retire after its *Check on the rig* |
| [wave_probe_sketch.md](wave_probe_sketch.md) | 77, 78 | Mark item 1 done (12-04) and item 5 decided (WP1 below 1.0 s) |
| [go_to_position_sketch.md](go_to_position_sketch.md) | *Go to position* (B2) | Keep; checked against `e7bd79b` |
| [gain_estimation_sketch.md](gain_estimation_sketch.md) | 79 (B4) | Check again against the code before starting (last 2026-11-18; 68 changed `analyse`) |
| [drive_correction_sketch.md](drive_correction_sketch.md) | B5 | The same check |

Retired 2026-12-07 (76), read them with `git show 97e32cf:<file>`: `catman_bin_sketch.md` (70,
done), `probe_file_time_sketch.md` (68, 69, done), `oscillator_gain_sketch.md` (dropped
2026-12-02; the measured stroke loss is in COMMISSIONING.md, Tests 5–7).

---

## P0. Today: the rig test of 2026-12-07

Plan and blanks: [rig_test_2026-12-07.md](rig_test_2026-12-07.md). The pass: probe vs WP1 within
1 % at 1.0 s, with no correction afterwards.

- [ ] **72. `probe_calibration`, WP1's static calibration from a catman record.** (laptop; yours,
  Claude's tests and docs) `rig_controller/src/probe_calibration.py`, new.
  Sketch: [probe_calibration_sketch.md](probe_calibration_sketch.md), *Changes* 1–2.
  **Done when:** the sketch's *Check* passes on `cAL_probe412.bin` and `check_probe412.bin`
  (`~/wave_sessions/2026-12-04_check5`; passed 2026-12-07), and today's `wp1_cal.bin` gives 8
  steps, residual ≤ 0.3 mm, drift at +3.0 cm ≤ 0.2 mm.
- [ ] **Fill in the results** of [rig_test_2026-12-07.md](rig_test_2026-12-07.md) (Claude's, from
  your numbers). If probe vs WP1 passes:
  - WP1's procedure (from 3 cm above the measuring hole down to 3 cm below, back to the middle,
    leave it there)
    into COMMISSIONING.md, *Ladertanken*, with today's slope, height and water temperature
    (Claude's).
  - Then 74 (merge to `master`).
  - If it fails: compare `wp1_cal.bin`'s still water with the plays' (the records' headers)
    before anything else.

---

## P1. Safety: stopping, and staying stopped (rig)

These are in COMMISSIONING.md and have been open since October. You own the drives since
2026-12-03, so the drive-setting decisions below are yours to take.

- [ ] **C34. Spring ropes and balance.** The ropes were frayed when inspected. Inspect, replace if
  worn; set the tension for 1.0 m.
  **Done when:** IndraWorks shows motor torque near 0 with the flap held upright at 1.0 m.
- [ ] **C9 + C10 + C11. Stops while moving, flap connected.** One session, with the mechanic:
  1. cancel as the paddle passes the middle at full speed (C9);
  2. the emergency stop mid-wave (C10, C11);
  3. the MGate's Ethernet cable pulled mid-wave (C10; the 500 ms fault timeout of C5 must switch
     the drive off);
  4. the Pi's cable pulled mid-wave;
  5. which way the flap moves for a positive command (C3), on video.

  **Done when:** each stops without moving back, the journal names the cause (`Driver fault:`
  or the soft stop), and a service restart recovers. Record each in COMMISSIONING.md.
- [ ] **C1. Narrow the ladertanken limits.** Unblocked: the gain table is confirmed (2026-12-01,
  12-04), so C33 can be closed. Compute the largest lab wave's angle and speed with today's table;
  set `min/max_position_deg` to that plus 10–20 % and `max_velocity_rpm` to 1.2 × its peak speed
  (yours, `wavemakers.yaml`).
  **Done when:** `play_dat <largest wave>.dat ladertanken --dry-run` passes, and the same wave
  25 % higher is refused. Test T4 keeps it so.
- [ ] **C15. A known-good backup of today's drive and gateway parameters.** Both IndraWorks
  exports (the wavemaker's, and the vertical drive's with S-0-0193 and the speed settings of
  Test 7), and the MGate's, dated, with the zero and limits written next to them. The
  repository has the MGate of 2026-11-11 only ([MGATE_config_backup/](MGATE_config_backup/README.md));
  the drives' `.par` files are on the stick only (2026-11-06).
  **Done when:** the `.par` files and their date are in `MGATE_config_backup/` (or a sibling
  folder), not only on the stick.
- [ ] **Vertical oscillator: the stop settings** (COMMISSIONING.md, *Vertical oscillator*,
  *Open*). Yours to decide:
  1. **S-0-0349 = 0.1 m/s³ (Drive Halt jerk).** Measure the stopping distance with one
     `systemctl stop` during 10 mm at 2 s; then 0, or a higher value. Until then the rule "don't
     stop the service during fast runs" stands.
  2. **P-0-4088 = 0x002A:** a bus failure is only a warning and the last command is kept. The
     proposal is 0x0028 (an error, like the wavemaker), which the controller's fault path relies
     on.
  3. **Brake under load:** the slide must not drop at mid-height, with the load and water.
  4. **The soft stop button within reach** of the vertical rig.

  **Done when:** each is decided and written into COMMISSIONING.md, and the stopping distance is
  measured.

---

## P2. What runs is what was tested

- [ ] **74. One deploy branch: merge `wave-probe` into `master`, the Pis back on `master`.**
  (yours; new 2026-12-07) The Pis have run `wave-probe` since 2026-12-03, while
  [rpi/README.md](rpi/README.md), *Update*, and every doc say `master`. `master` is 24 commits
  behind; its one extra commit (`a90883d`) is already in `wave-probe` (`git cherry`). After 12-07
  passes:
  1. merge, and switch both Pis to `master`;
  2. delete the merged branches: `bugfix-items-20-25`, `feat-transfer-function`,
     `feat-vertical-oscillator`, `feat/wave-generation` (`feat/windows-lab-pc` and
     `feat-carriage` dropped 2026-12-07, local and on GitHub; their tips were `b1510ea` and
     `a2fbe93`);
  3. from then on, branches merge into `master` after their rig check, and the Pis pull only
     `master`.

  **Done when:** S2 and S5 pass.
- [ ] **75. Gate the C++ too.** (yours, or Claude's if you say; new 2026-12-07) The pre-push hook
  runs the 440 Python tests only. `controller_node`, the actuators and the drivers are tested only
  when someone runs `colcon test`, and B1 is C++. Add to `.githooks/pre-push`:
  `colcon build` and `colcon test` for `rig_controller`, `mgate5101_driver` and
  `linmot_serial_driver`, then `colcon test-result`. Run it only when the push changes a `.cpp`,
  `.hpp` or `CMakeLists.txt`, so pushes of docs stay fast. CI on GitHub
  ([remaining_items_sketch.md](remaining_items_sketch.md), 58) only once someone else pushes.
  **Done when:** a push with a deliberately failing gtest is refused.
- [ ] **B1. `controller_fixes`: finish, merge, check on the rig.** (yours; Claude's tests)
  29–32 are coded (`4c45298`). Left on the branch:
  - rebase onto `master` (after 74), and check `oscillator.yaml` keeps both
    `disable_timeout_ms: 3000` and 4300 rpm;
  - **56**, log when soft stop messages resume
    ([remaining_items_sketch.md](remaining_items_sketch.md), 56);
  - **45**, one line after `Driver fault:` (same sketch, 45; option (b));
  - **55**, units in `Drive status` (same sketch, 55);
  - 59's two details in `play_dat`'s record: the `limits` line's float noise
    (`0.11357500000000001` → `0.11358`) and `upright upright at`.

  **Done when:** the gtests pass (75), then
  [controller_fixes_sketch.md](controller_fixes_sketch.md), section 5, on the rig. Its step 3
  (`systemctl stop` mid-wave at the fastest lab wave) also measures the time 29 bounds.
- [ ] **56. The soft stop gap after start.** (rig; part of B1's rig check) In 1 of 3 restarts on
  2026-12-03, `No Soft stop message received` 0.88 s after `Managed nodes are active`. Fail-safe,
  but mid-wave it stops the run.
  **Done when:** with B1's recovery log in, ten restarts recorded with
  `ros2 bag record .../soft_stop` show whether the gap is in the publisher (gap in the bag) or the
  controller (no gap in the bag); then decide the fix.
- [ ] **80. Decide: does `run.sh` refuse a `-dirty` tree?** (yours; open since 59) The RPi5 ran
  `4728d8e-dirty` on 2026-12-03 from an uncommitted yaml. Refusing makes every run traceable to a
  commit; `WATER_DEPTH` and the oscillator centre (54) already keep per-session values out of
  tracked files.
  **Done when:** decided; if yes, `test_oscillator_centre.py`'s `run.sh` test covers the refusal.
- [ ] **54. The oscillator's centre from `/etc/default/oscillator`: the rig check.** (rig) Code,
  tests and docs done 2026-11-18.
  **Done when:** [oscillator_centre_sketch.md](oscillator_centre_sketch.md), *Check on the rig*,
  passes; then retire the sketch.

---

## P3. The measurement chain

- [ ] **73. A shared folder on the catman PC for bags and `.bin` records.** (rig; Claude's docs)
  Admin rights: yes (2026-12-04). catman saves locally and the `.bin` is copied to the share after
  each run; each Pi copies its bags there after the session (`cifs` or `rsync`); the laptop
  reads from there; the stick is no longer the way data leaves the lab.
  **Done when:** one session's `.bin` and bags reach the laptop through the share alone, and the
  setup is in [windows/README.md](windows/README.md).
- [ ] **77. The probe as a service on the RPi4.** (rig) Coded (`probe@.service`, `probe.sh`).
  [wave_probe_sketch.md](wave_probe_sketch.md), item 2.
  **Done when:** after a reboot of the RPi4, `surface_elevation` publishes at 20 Hz in
  `/wavemakers/ladertanken` with no shell open.
- [ ] **78. The probe's checks before it runs unattended.** (rig)
  [wave_probe_sketch.md](wave_probe_sketch.md), item 4: unplug and reset (with the service), an
  hour's soak, the clocks over 1 h, the latency floor (`gpiomon`).
  **Done when:** each passes as written there.
- [ ] **B6. The probe's stamp creep (~0.1 ms/min, on one clock).** (laptop; investigation) Log the
  raw (`t_send`, arrival) pairs behind a parameter that is off by default, and replay `ClockFit`
  offline. [wave_probe_sketch.md](wave_probe_sketch.md), item 3. Needed for phase, not for the
  gain; after 77 and 78.
- [ ] **Record the probe's limits where it is used.** (Claude's docs) Below 1.0 s and steeper than
  1/40, use WP1 (decided from 12-01, 12-03 and 12-04): into
  [wave_probe/README.md](wave_probe/README.md) and the sketch's item 5.
- [ ] **43's leftover:** rescale the 2026-11-13 and 11-17 analyses with `--probe-scale 1.066` if
  they are used again. No work otherwise.

---

## P4. Maintainability

- [ ] **76. Docs: retire what is done.** (Claude's; new 2026-12-07)
  - [x] Done 2026-12-07: `catman_bin_sketch.md`, `probe_file_time_sketch.md` and
    `oscillator_gain_sketch.md` deleted; links point at `git show 97e32cf:<file>`.
  - Bring the status lines of the sketches in [Sketches](#sketches) up to date.
  - Move the rig test files into `rig_tests/` and drop `homework.md` once its items are in this
    file.

  **Done when:** T9 passes and no sketch's status line names a finished item as open.
- [ ] **61. Split `controller_node.cpp`.** (yours; after B1) 1483 lines, its test 2059. Lifecycle,
  goal execution, soft stop / fault handling in their own files, with no change in behaviour.
  [remaining_items_sketch.md](remaining_items_sketch.md), 61.
  **Done when:** the gtests pass unchanged (75).
- [ ] **65. Lint the Python.** (yours) `ruff` with `E,F,W,I,B`, line length 100; fix the first run
  in one commit, then add it to the hook. Touches every Python file: after B1 and the open
  branches. [remaining_items_sketch.md](remaining_items_sketch.md), 65.
- [ ] **60. `test_driver`: move its three checks into `test_mapping`, delete the stub.** (Claude's;
  driver tests only) [remaining_items_sketch.md](remaining_items_sketch.md), 60.
- [ ] **Rig-agnostic configuration** ([Planned features](#rig-agnostic-configuration)). After B1.
  It is what 19 (the linear rigs) and the carriage wait for: without it each new rig copies a
  launch file.
- [ ] **71. Split `rig_controller` into more packages.** Postponed (2026-12-03); after 61 and the
  rig-agnostic configuration. Suggested split (imports as of `481d695`):

  | Package | What goes in | Depends on | Runs on |
  |---|---|---|---|
  | `rig_actuators` (C++ library, new) | `actuator.hpp`, `drive_scale.hpp`, `indradrive_actuator.*`, `linmot_actuator.*`; tests `test_indradrive_actuator`, `test_linmot_actuator`, `fake_mgate.hpp` | `mgate5101_driver`, `linmot_serial_driver`, `rclcpp_lifecycle` | Pis |
  | `rig_controller` (what stays) | `controller_node`, `bridge_node`, `wave_math.*`, `wave_trajectory.*`, `fake_controller.py`; their tests | `rig_actuators`, `rig_interfaces` | Pis |
  | `rig_motion` (Python, new) | `rig_limits`, `motion_files`, `play_dat`, `generate_waves`, `generate_oscillations`; their tests | numpy, yaml | laptop and Pis |
  | `rig_analysis` (Python, new) | `transfer_function`, `catman_bin`, `probe_calibration`, `wave_probe`'s `probe_bag_to_csv` | `rig_motion`, scipy, `rosbag2_py` | laptop |
  | `soft_stop` (optional) | `soft_stop.py`, `test_soft_stop.py`, `test_launch_soft_stop.py` | gpiozero, `rclpy` | Pis |

  `rig_motion` first (it sets the Python package layout, `ament_cmake_python`), then
  `rig_analysis`, then `rig_actuators`. `ros2 run rig_controller …` changes package in the
  docs, `rpi/soft_stop.sh`, the launch files and the `exec_depend`s. Details:
  `git show 97e32cf:TODO.md`, item 71.

---

## P5. Features and rig-dependent work

- [ ] **79 (B4). Gain model, stage 0.** (yours; Claude's tests) `transfer_function` writes the raw
  error and the run's facts; `gain_model.py` pools every run into one curve with error bars.
  [gain_estimation_sketch.md](gain_estimation_sketch.md), *Changes* 1–2. First in this tier: it
  turns every probe run into a check of the table, and would have shown WP1's 6.2 % error
  (found only on 2026-12-01) and its curvature (12-04) as runs that disagree.
  **Done when:** the sketch's *Check* 1 reproduces the 2026-12-01 table within its error bars.
- [ ] **B2. Go to position, steps 1–4.** (yours; Claude's tests)
  [go_to_position_sketch.md](go_to_position_sketch.md). No rig needs it before the sloshing rig
  or the carriage (2027); step 2 (the trapezoid, a pure function) is a good evening on its own.
- [ ] **B5. Drive correction.** (yours) [drive_correction_sketch.md](drive_correction_sketch.md).
  After 79; uses its model as Ĥ.
- [ ] **46 + 51. Vertical oscillator: with the load, and the experimenters' values.** (rig, with
  the experimenters) Record the measured motion with every run (decided 2026-12-02: no gain
  table). Ask for the fastest goal (π × stroke / period) and the strokes at short periods; lower
  `max_velocity_rpm` to 1.2 × that if it is well below 0.4 m/s; set
  `max_goal_acceleration_mps2` and `min_period_s` once the loaded tests show the limits. The
  operating mode (0x000B) is the only fix for the stroke loss: yours to try (COMMISSIONING.md,
  *Vertical oscillator*, *Open*).
- [ ] **49. The page's heartbeat margin.** (Pi; probably closes with no code)
  **Done when:** `journalctl -u wavemaker@ladertanken -u oscillator@ladertanken --since 2026-11-11 | grep 'No page acknowledged'`
  shows no gaps over 0.5 s (keep 1.5 s, close), or decides per
  [remaining_items_sketch.md](remaining_items_sketch.md), 49. Check 57's browser test at the same
  time (start and stop a wave from the page, no gaps).
- [ ] **Trigger output** ([Planned features](#trigger-output)). First ask the lab's acquisition
  what it needs.
- [ ] **19. Linear drives (lilletanken, mclab): set their units.** Deferred until they have
  gateways; after the rig-agnostic configuration.
  [remaining_items_sketch.md](remaining_items_sketch.md), 19.
- [ ] **50. Sloshing oscillator on the ladertanken Pi: the last check.** 2027, when the sloshing
  rig is connected. Steps: `git show 97e32cf:TODO.md`, item 50.
- [ ] **52. `mgate_example`: `--step`, `--speed`, `--min`/`--max`; install it.** (Claude's;
  optional) [remaining_items_sketch.md](remaining_items_sketch.md), 52.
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
| S4 | laptop | the analysis chain, end to end | `transfer_function` on `~/wave_sessions/2026-12-04_check5` (both instruments, play a) with today's code | WP1 1.003 / probe 0.983 at 1.0 s, as recorded in [rig_test_2026-12-04.md](rig_test_2026-12-04.md) |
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

## Removed on 2026-12-07 (done)

Full text: `git show 97e32cf:TODO.md`. 36 (soft stop during activation, rig 12-03), 43 (gain
table and timeline, 12-01; leftover in P3), 57 (cross-origin POSTs; the browser check moved to
49), 58 (pre-push hook; C++ gate in 75), 59 (commit in each record, rig 12-03; two details moved
to B1), 66 (upright before the first file goal, rig 12-03), 67 (walk warning), 68 and 69 (probe
CSV on the file's time, 12-04), 70 (catman `.BIN`, 12-04).

## Planned features (all rigs)

Decided but not started. Each feature says what and why, the decisions taken, and the steps.

### Go to position

An action that moves a rig to a position with a given maximum velocity and acceleration, for
CLI users. First wanted for the LinMot sloshing oscillator and a future carriage; available on
every rig (for the wavemakers it is not needed, but costs nothing).

#### Decisions (2026-10-27)

- **For CLI users.** LabVIEW is no longer a target client, so the bridge gets nothing new. The
  existing web page stays as simple as it is; a separate page may come later and can use the
  same action.
- **An action, not a service.** Ctrl-C on `ros2 action send_goal` cancels the goal, and the
  controller halts the drive; Ctrl-C on `ros2 service call` only stops waiting while the move
  goes on. The action also gives feedback during long moves (a carriage), reports a rejection at
  once, and avoids the blocking service thread that `return_to_upright` needs.
- **The drive makes the profile where it can, the controller streams one otherwise.** A drive
  that can do a positioning move with position, velocity and acceleration gets one command and
  runs it itself (on the LinMot: smooth, and no 50 Hz stepping, so none of the hum found in
  OSCILLATOR.md, step G). Other drives get a trapezoidal profile streamed at the control rate,
  as waves are.
- **On all rigs.** No parameter to switch it off.
- **Absolute position** in metres in the rig's own frame, as `upright_position_m` and the travel
  limits.

#### Behaviour

```bash
ros2 action send_goal /oscillators/sloshing/go_to_position rig_interfaces/action/GoToPosition \
  "{position: 0.15, max_velocity: 0.1, max_acceleration: 0.5}" --feedback
```

Expected: `Goal accepted`, feedback lines with the measured position and the remaining distance,
then a result with `status` SUCCESS and `final_position` within the tolerance of 0.15. Ctrl-C
before the end prints `Canceling goal...`; the slide stops and holds.

- **Rejected at once**, with the reason in the result's `message`, for:
  - a position outside the travel (`travel_minimum_m` / `travel_maximum_m`, or the limits from
    `min_position_deg` / `max_position_deg` for an angular drive);
  - `max_velocity` or `max_acceleration` ≤ 0;
  - `max_velocity` above the drive's maximum (`Actuator::max_velocity_mps()`);
  - `max_acceleration` above `max_goal_acceleration_mps2` (when set) or the drive's maximum;
  - the soft stop engaged, a fault, or another goal or a return running.
- **During the move:** cancel, the soft stop or a fault halts the drive; the result says which.
  Feedback: `position` (measured), `remaining` (distance to the target).
- **Done** when the position is within `tolerance` of the target and the motion has ended
  (native: the drive's own status; streamed: the profile has finished). Timeout: the profile's
  duration plus `return_to_upright_timeout_margin_s`.
- `tolerance` 0 means `return_to_upright_default_tolerance_m`.
- Mutual exclusion with `move_<rig>` and `return_to_upright` uses the controller's existing
  busy logic.

#### Interface

```
# rig_interfaces/action/GoToPosition.action
float64 position          # m, absolute in the rig's frame
float64 max_velocity      # m/s, > 0
float64 max_acceleration  # m/s^2, > 0
float64 tolerance         # m; 0 = return_to_upright_default_tolerance_m
---
uint8 SUCCESS=0
uint8 CANCELED=1
uint8 REJECTED=2
uint8 FAULT=3
uint8 STOPPED=4           # soft stop
uint8 TIMEOUT=5
uint8 status
float64 final_position    # m, measured
string message
---
float64 position          # m, measured
float64 remaining         # m, to the target
```

#### Native moves in the actuator

A new optional capability on `Actuator` (`rig_controller/src/actuator.hpp`); drives without it
keep the defaults and get the streamed profile:

```cpp
// A single positioning move run by the drive's own profile generator. Only drives that honour
// position, velocity and acceleration together return true; the others get a streamed profile.
virtual bool supports_native_move() const {return false;}
// Starts the move; false if the drive refused it. The target is in actuator units
// (to_actuator_setpoint()).
virtual bool move_absolute(const ActuatorSetpoint & target) {(void)target; return false;}
// True once the drive reports the move finished (in target, no motion active).
virtual bool native_move_done() const {return false;}
```

| Drive | Path | Why |
| --- | --- | --- |
| LinMot (`LinMotActuator`) | native | VAI is exactly position + velocity + acceleration; done = status bits `kInTargetPosition` set and `kMotionActive` clear (`linmot/linmot_drive.h`). |
| IndraDrive (`IndraDriveActuator`) | streamed | Positions with a velocity limit, but takes no acceleration. |
| Future carriage | depends on its drive | Behind the same interface. |

To check first, on the LinMot: the bridge keeps sending the latest target every cycle. The
command-count firmware (OSCILLATOR.md, 2026-10-22) should make the drive treat a repeated
command with the same count as the same command, so one `move_absolute()` is one move and is not
restarted every 20 ms. Confirm with the simulator and on the rig.

#### Streamed profile

A trapezoid: accelerate at `max_acceleration` to `max_velocity`, cruise, brake at
`max_acceleration`; a triangle when the distance is too short to reach `max_velocity`. A pure
function next to `wave_math` (`rig_controller/src/`), sampled at the control rate and written
through `publish_and_write_setpoint()` like waves and returns, with the velocity and
acceleration caps from the goal.

#### Steps

- [ ] **1. Interface:** `GoToPosition.action` in `rig_interfaces` (`CMakeLists.txt`).
- [ ] **2. Trapezoidal profile** with unit tests: duration, peak velocity and acceleration, the
  triangle case, ends exactly at the target, zero distance.
- [ ] **3. Actuator:** the three methods in `actuator.hpp`; the LinMot implementation, tested in
  `test_linmot_actuator.cpp` against the simulated bridge (one command is one move, done is
  reported, halt during a move); the IndraDrive keeps the defaults.
- [ ] **4. Controller:** the action server `go_to_position` in `controller_node.cpp`, native and
  streamed paths, sharing the busy logic, soft stop and fault handling; tests in
  `test_controller_node.cpp` with `FakeActuator` for both paths, cancel, soft stop, fault and
  every rejection.
- [ ] **5. Docs:** a short CLI section in README.md.
- [ ] **6. Rig test, oscillator:** moves of a few sizes and speeds; Ctrl-C mid-move; the soft
  stop mid-move; a rejection (outside the travel). Listen: a native move should be quiet. Then
  one streamed move on the ladertanken wavemaker.

Unit tests (no hardware):

```bash
cd ~/ros_ws
colcon build --packages-up-to rig_controller
colcon test --packages-select rig_controller linmot_serial_driver
colcon test-result --verbose
```

Expected: `Summary: N tests, 0 errors, 0 failures`.

#### Open

- Whether `return_to_upright` should become a go-to-position to the upright with default
  limits (the service stays for compatibility). Decide after step 4.

### Rig-agnostic configuration

Make adding a rig (a future carriage, or others) a matter of one yaml file, plus an `Actuator`
class only when the rig uses a new drive family. The drive is already chosen by config
(`drive_name`); the rig name and the way a goal becomes a trajectory are not.

**When:** not started. On its own branch.

#### Decisions (2026-10-28)

- Three separate settings, none inferred from another:
  - **drive** (`drive_name`): how setpoints reach the hardware. Already done.
  - **rig** (`rig`): a name only. It gives the action and topic names (`move_<rig>`,
    `<rig>_setpoint`, ...) and nothing else.
  - **motion model** (`motion_model`): how a goal becomes a trajectory.
- No list of allowed rig names anywhere in the code.
- Rig-neutral renames of `upright`, `return_to_upright`, `wavemaker_transfer_gain` and
  `wavemaker_position_offset_` are left out for now: they break configs, the service and the web
  page. Revisit if a third rig makes the names confusing.

#### Today

The rig name is checked against `wavemaker` / `oscillator` in `controller_node.cpp` (`on_configure`),
`bridge_node.cpp`, `rig_web/launch/web.launch.py`, `rig_web/launch/demo.launch.py`, `RIG_TEXTS` in
`rig_web/scripts/web_server.py` and the `case` in `rpi/run.sh` / `rpi/stop.sh`. The motion is
picked from `rig_ == "wavemaker"` plus `wavemaker_type` in `controller_node.cpp` (configure
checks, the gain table, `trajectory_.configure()`) and `geometry.type == "oscillator"` in
`wave_trajectory.cpp`.

#### Steps

- [ ] **1. Motion model.** Replace `wavemaker_type` with `motion_model`: `piston`, `flap` or
  `stroke` (H is the peak-to-peak travel, no wave theory; today's oscillator). Add
  `{"wavemaker_type", "motion_model"}` to the rename table so old configs fail with a clear
  message. Each model's parameter checks (depth, hinge, attachment height, gain table) run only
  for the models that use them; the gain table and `water_depth` only for `piston` and `flap`.
  `WavemakerGeometry::type` takes the same three values. Update `wavemakers.yaml` and
  `oscillator.yaml`. Tests: `test_wave_trajectory.cpp` (stroke ignores depth and gain),
  `test_controller_node.cpp` (each model's rejections; an unknown model fails configure; the old
  name is rejected).
- [ ] **2. Free rig name.** `rig` must be a valid ROS name token (letters, digits, `_`, not
  starting with a digit); drop the enum checks in the controller and the bridge. Move the web
  texts into the rig's yaml under the web server (`machine`, `motion`, `a_motion`, `title`,
  `height_label`, ...), with generic defaults ("rig", "motion") so a new rig works without
  touching `web_server.py`. `web.launch.py` and `demo.launch.py` take the namespace directly
  instead of deriving it from the rig. Tests: a controller and bridge configured with
  `rig: carriage` publish `carriage_setpoint` and serve `move_carriage`.
- [ ] **3. One launch file.** A generic `rig.launch.py` (controller, bridge, lifecycle manager
  with `attempt_respawn_reconnection: False`, soft stop, web) taking `config` (yaml path) and
  `namespace`. `lab.launch.py` and `oscillator.launch.py` become thin wrappers, or go. On the
  Pi, `run.sh` / `stop.sh` read `LAUNCH_CONFIG` and `NAMESPACE` from the unit's
  `/etc/default/<unit>` file instead of a `case` per rig; the units stay one per rig, so
  `refuse_if_busy.sh` and the sudoers lines do not change.
- [ ] **4. Docs:** a short "Adding a rig" section in README.md: the yaml keys every rig needs,
  the three settings above, and when a new `Actuator` is needed.
- [ ] **5. Rig test** on the ladertanken Pi, both rigs through the services: start, a wave from
  the page, `systemctl stop`, and the mutual exclusion (`rpi/README.md`, *Rig test* and
  *Oscillator → Rig test*).

Later, with [Go to position](#go-to-position): oscillate around the position the rig is at when
the goal arrives, not only around `upright_position_m` (a carriage moves somewhere first, then
oscillates). Today a goal must start from upright.

Unit tests (no hardware):

```bash
cd ~/ros_ws
colcon build --packages-up-to rig_controller rig_web
colcon test --packages-select rig_controller
colcon test-result --verbose
```

Expected: `Summary: N tests, 0 errors, 0 failures`.

### Trigger output

A hardware signal for external equipment (data acquisition, cameras) that follows the runs of a
motion file. The generators already write a `trigger` channel (1 during each run, 0 at rest, as
`make_test_dat.py`); nothing reads it: `play_dat` sends only positions, and the controller and
the Pi have no trigger output.

**When:** not started. First find out what the lab's acquisition needs.

#### Open

- **Who uses it, and what does it expect?** A level (high while recording) or an edge (a pulse
  at start); voltage and connector.
- **When is it on?** During the run (today's channel); from when the waves reach the model until
  they have passed (needs the paddle-to-model distance and the group velocity; irregular runs need
  a rule, e.g. at Tp); or a pulse at the start of each run.
- **How does it leave the Pi, in step with the paddle?**
  - The controller switches a GPIO output at goal start and end, or plays a trigger array with
    the positions: accurate to the control cycle; changes the action, the controller and wiring.
  - `play_dat` switches a GPIO output when a goal is accepted and finished: simpler, accurate to
    tens of milliseconds.
  - No hardware trigger: record continuously and align afterwards from the `<rig>_setpoint` and
    position topics or the run table's times.

Until then the generator keeps writing 1 during each run; changing the channel has no effect on
the rig.

### Transfer function from every run (long term)

Pool every run's transfer gain (from `transfer_function` today, and live from a wave probe on a
topic later) into one smooth gain model per wavemaker, with an error bar per period. The model
flags runs that disagree with it and prints a suggested gain table. The design is in
[gain_estimation_sketch.md](gain_estimation_sketch.md).

**When:** not started. Stage 0 (offline pooling) needs nothing new; the live stages need a probe
on a topic. Item 43 first.

Smaller additions to `transfer_function` on the way:

- With three probes, separate the incident and reflected waves (Mansard & Funke 1980) and use
  the incident wave in place of the smoothing over the reflection's ripple.
- The drive's absolute delay, which the record can't give: `--bag <bag>` with
  `wavemaker_setpoint` and `wavemaker_position`, published in the same control cycle. Pair them
  by message order, not receive time (`Float64`, no stamp; bags arrive in bursts). Or a played
  trigger recorded in catman (*Trigger output*).
