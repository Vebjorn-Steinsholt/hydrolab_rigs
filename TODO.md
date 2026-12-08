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

## P1. Safety: stopping, and staying stopped

- [ ] **C16. An emergency stop for the ladertanken wavemaker.** (rig; needs an
  electrician) Today only the circuit breaker cuts its power; the vertical oscillator has an
  e-stop.
  **Next:** book an electrician.
  **Done when:** an e-stop within reach of the tank removes the wavemaker drive's power, tested
  mid-wave, and STARTUP.md, README.md and COMMISSIONING.md name it instead of the breaker.
- [ ] **Vertical oscillator: the stop settings.** (yours; rig) COMMISSIONING.md, *Vertical
  oscillator*, *Open*. **Waiting for a suitable load** (2026-12-08): point 3 needs it, and the
  stopping distance in 1 is best measured with it too.
  **Next:** decide each, and write it into COMMISSIONING.md:
  1. **S-0-0349 = 0.1 m/s³ (Drive Halt jerk):** measure the stopping distance with one
     `systemctl stop` during 10 mm at 2 s; then 0, or a higher value. Until then: don't stop the
     service during fast runs.
  2. **P-0-4088:** done, 0x0028 since 2026-12-08 (a bus failure is an error).
  3. **Brake under load:** the slide must not drop at mid-height, with the load and water.
  4. **The soft stop button within reach** of the vertical rig.

  **Done when:** each is decided and recorded, and the stopping distance is measured.

---

## P2. What runs is what was tested

- [ ] **75. Gate the C++ too.** (yours, or Claude's if you say; laptop)
  **Next:** in `.githooks/pre-push`, when the push changes a `.cpp`, `.hpp` or
  `CMakeLists.txt`: `colcon build` and `colcon test` for `rig_controller`, `mgate5101_driver`
  and `linmot_serial_driver`, then `colcon test-result`.
  **Then:** CI on GitHub ([remaining_items_sketch.md](sketches/remaining_items_sketch.md), *58,
  later: CI*) only once someone else pushes.
  **Done when:** a push with a deliberately failing gtest is refused.
- [ ] **B1. Merge `controller_fixes` into `master`.** (yours) Its rig check passed 2026-12-08
  (see *Done*).
  **Next:** merge into `master` and push; the RPi5 back on `master` (`git switch master`,
  `git pull`, `colcon build`, restart). Then Claude retires controller_fixes_sketch.md.
  **Done when:** `master` holds `controller_fixes` and the RPi5 runs it.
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
- [ ] **56. The soft stop gaps: watch only.** (rig; downgraded 2026-12-08 from P2)
  **2026-12-08, B1's build (logs each gap's length):** three gaps of 220–346 ms, each as a ROS
  process connected to the rig's nodes: a `ros2 service call` started mid-wave (338 ms, **aborted
  the wave**), and `play_dat` starting (220 ms; 346 ms likely the same). None in 30 min idle, none
  from `ros2 topic list` mid-wave or ten `ros2 node list --no-daemon` (discovery alone does not do
  it). `soft_stop` logged nothing. So `soft_stop_timeout_s` 0.2 -> **0.5 s** in both yamls
  (`12a439b`, `381f500`); the soft stop is not the e-stop. Earlier, at start-up:
  `No Soft stop message received` 0.6–0.9 s after `Managed nodes are active`, in 2 of 16 starts
  (2026-12-03: 1 of 3; 2026-12-08: 1 of 13). It fails safe (treated as pressed) and
  clears by itself when messages resume.
  On 12-08 the `soft_stop` node ran steadily; the gap followed a slow publisher-controller match
  (first message 2.9 s after configure; 1 of 2 slow, 0 of 11 fast), so most likely DDS delivery.
  Not the cause: the button pressed at start (0 of 5).
  **Next:** nothing of its own: deploy the 0.5 s and watch `resumed after` in the journal.
  **Done when:** none over 500 ms in a month of sessions (then: close); a gap over 500 ms means
  finding which side stalls (a timing log in `soft_stop`, or `ros2 bag record .../soft_stop`
  while starting `play_dat`).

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
| S8 | rig | the gain table, each rig day | the 1.0 s control of `check5.dat` with the probe | measured / table 0.98–1.02 on both instruments; probe vs WP1 within a few % (wave probes aren't precise to 1 %) |

S8's results so far: 12-01 0.993, 12-03 0.978 (probe), 12-04 0.984 (probe), 12-07 0.998 (probe)
and 0.985 (WP1). Keep adding to this
list (79 will read it).

## Tests to add

New tests that would catch the problems of the last two months earlier. Claude's unless marked.

| # | Test | Catches | Where |
|---|---|---|---|
| T1 | The gtests in the pre-push hook (75) | a C++ change that breaks the controller, reaching a Pi | `.githooks/pre-push` (yours) |
| T2 | **Recorded-data regression:** a trimmed fixture from 2026-12-04 (WP1, `WM_Position` and the probe CSV around the 1.0 s run, a few hundred kB) and its `.dat`; `transfer_function` must give 1.003 and 0.983 within 0.2 % | analysis changes that move the gain (68, 69, 70 all touched `analyse`; B4 and B5 will) | `rig_controller/test/test_transfer_function.py`, `test/data/` |
| T3 | **Full stack on fakes:** launch the wavemaker's nodes with `FakeMGate`, play a two-run `.dat` with `play_dat`, check both goals `SUCCEEDED` and the record's commit, `file t0`, `sent` | the launch files, lifecycle manager, bridge and `play_dat` together, today only tested one at a time | a launch test in `rig_controller/test/` |
| T4 | **Limits against the lab's waves:** the largest lab wave with the current gain table and geometry must fit the yaml's limits with 10–20 % margin, and not more | a gain-table edit that pushes the largest wave past the limits, or limits left wide (since C1, 2026-12-08: 0.171 m at 1.3 s needs ±219° / 177 rpm against ±250° / 215 rpm) | `rig_controller/test/test_rig_limits.py` |
| T5 | **Restart loop on the Pi:** a script that restarts `wavemaker@ladertanken` N times and counts `No Soft stop`, `Driver fault` and activation failures | 56 and start-up races, with numbers instead of "1 in 3" | `rpi/restart_check.sh` (new) |
| T6 | **Fault injection, each term** (rig): the MGate cable out mid-wave, the power cut mid-wave (the e-stop once C16 is done) | regressions in the fault path after B1 and 61 | COMMISSIONING.md, a *Procedures* step |
| T7 | **Config consistency:** every `*.yaml` the launch files load parses, every key the controller declares is known, and the rename table catches the old names | a yaml typo found only at configure on the Pi | `rig_controller/test/` |
| T8 | `probe_calibration` on the two 2026-12-04 records (72's tests) | the curvature and zero drift that misled 12-04 | `rig_controller/test/test_probe_calibration.py` |
| T9 | **Docs links:** every relative link in a `.md` resolves, and every TODO item number cited in a sketch exists here or in COMMISSIONING.md | links to retired sketches and removed items (76) | a small pytest in the hook |

## Done

Newest first; the item's full text is in the commit named, or in `git show 97e32cf:TODO.md` for
items removed on 2026-12-07.

- **2026-12-08:** B1's rig check, `controller_fixes` at `2ef9466` on the RPi5
  ([controller_fixes_sketch.md](sketches/controller_fixes_sketch.md), section 5): 36 at start-up
  and 30 min idle; 29: `systemctl stop` at full speed, `Drive disabled in 0.04 s` (already still
  after the cancel's `halt()`), 3000 ms stays; 31: `stop_wave` and the page's Stop cancel a
  running wave; 55: the vertical's `Drive status` in `mm` and `10 mm/min`. Merge left (B1).
- **2026-12-08:** the rig test of 2026-12-07 passed (probe / table 0.998, WP1 0.985, probe vs WP1
  1.014 against "within a few %"; [rig_test_2026-12-07.md](rig_tests/rig_test_2026-12-07.md), WP1
  in COMMISSIONING.md). 72: `probe_calibration` with `--discard-step` (`b98cac3`), sketch retired
  (`c0aa9b9`). C34: the ropes inspected, not worn, tested with a wave (torque at upright not
  recorded). 74's merge: `wave-probe` into `master` (`d809f54`), the four merged branches
  deleted; both Pis on `master` (the RPi4 now a clone), `wave-probe` deleted (74 done). 56
  downgraded to watch only (P5). The page clears the return's reply when the paddle
  moves again (`2a5eea5`). C15: both drives' `.par` and the gateway backed up (`315e79f`), the
  zero and limits in [MGATE_config_backup/README.md](MGATE_config_backup/README.md). P-0-4088 =
  0x0028 on the vertical drive. C9 + C10 + C11, the stops while moving, flap connected: cancel
  at full speed through the middle, the power cut at the breaker (`F2026`), the MGate's cable and
  the Pi's cable (both `Modbus link to gateway lost`); each stopped without moving back, named its
  cause and recovered with a service restart (the soft stop mid-wave passed earlier). C3: the
  flap's direction confirmed. The wavemaker has no e-stop yet: C16 added. C1: the ladertanken
  limits narrowed to ±250° and 215 rpm (`2ef9466`; the largest lab wave, 0.171 m at 1.3 s, needs
  ±219° and 177 rpm), the wave passes on the RPi5, dry run and in water; C33 closed with it.
- **2026-12-07:** TODO laid out as next action and done-when only; homework.md folded into
  *Before the next rig test*; the *Planned features* designs moved into sketches. 76's other
  parts: `rig_tests/` and `sketches/` folders (`0f2def1`), sketch status lines, retired sketches.
  B1's code, on `controller_fixes`: rebased onto `wave-probe` (`1245f3e`); the record's rounded
  limits and `upright at` line (`3a8c734`, tests `5504866`); 55, the drive's own units in
  `Drive status` (`db895ed`); 45, the line after `Driver fault:` (`7494ad3`); 56, the soft
  stop's resume log with the gap (`969955b`). 72's tool, tests and docs (`80f4ed1`, lint
  `f790b18`).
- **2026-12-07, removed from the list when it was reprioritised:** 36 (soft stop during
  activation, rig 12-03), 43 (gain table and timeline, 12-01; leftover in P3), 57 (cross-origin
  POSTs; its browser check is in 49), 58 (pre-push hook; the C++ gate is 75), 59 (commit in each
  record, rig 12-03; two details in B1), 66 (upright before the first file goal, rig 12-03), 67
  (walk warning), 68 and 69 (probe CSV on the file's time, 12-04), 70 (catman `.BIN`, 12-04).
