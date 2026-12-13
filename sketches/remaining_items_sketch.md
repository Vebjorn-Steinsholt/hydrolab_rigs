# Sketch: the open TODO items that had no sketch

What to code (or decide) for each open item in [TODO.md](../TODO.md) that had no design yet, and
why. Items 29, 30, 31, 32 and 36 were in controller_fixes_sketch.md (retired, `git show fbb1d96:sketches/controller_fixes_sketch.md`),
54 in [oscillator_centre_sketch.md](oscillator_centre_sketch.md), and the long-term part of 43 in
[gain_estimation_sketch.md](gain_estimation_sketch.md).

**Status (2026-12-12):** open: 19, 49, 52, 60, 61, 65, 80, and 58's later part (CI); 61 is
sketched in [controller_node_split_sketch.md](controller_node_split_sketch.md). 56, 55 and 45
are done: rig-checked with B1 and merged into `master` 2026-12-08 (56 is watch only, TODO P5).
**Next:** 80 (small, and independent of the rest), then 61. 60 and 52 have
no code blocks yet (both are Claude's). The done items' sections (57–59, 62–64, 66, 67; 59 and
66 passed on the rig on 2026-12-03) are in `git show 80f4ed1:remaining_items_sketch.md`.

**No sketch, on purpose:**

| Item | Why |
|---|---|
| 43 | A rig session; its plan is in the TODO entry itself. |
| 46 | Drive tuning with the drive's owner, from about 2026-11-23. Options (1) and (2) are listed in the entry. |
| 50 | A rig check, postponed to 2027. The steps are in the entry. |
| 51 | Needs the experimenters' numbers. The formula and what to set are in the entry. |
| 53 | Only if the gateway's resends become a problem. Remedies are ordered in the entry. |

## Order

1. **80**: small, and touches only `rpi/run.sh` and its tests.
2. **61**: `controller_fixes` is merged and 75 gates the C++, so it can start.
3. The rest when convenient.

## 58, later: CI

58 itself is done (the pre-push hook). Later: `.github/workflows/test.yml` on
`ros:jazzy-ros-base`, running `rosdep install --from-paths . -y`, `colcon build`, then
`colcon test` and `colcon test-result --verbose`. Do this only if the hook isn't enough, for
example once someone else pushes too.

## 56. Log when soft stop messages resume

Homework B1, with 55 and 45 (controller_fixes_sketch sections 2–4 are done). The code blocks follow
the same rule as there: copied from `89ad9e4` with the surrounding lines, `// NEW` /
`// CHANGED` / `// REMOVE` on the lines to type. Claude writes the tests.

**Problem.** A gap is logged when it starts but not when it ends, so the journal can't show how
long it was.

**Decision.** Log the recovery in the subscription callback, not in
`check_soft_stop_liveness()`. The callback already calls
`soft_stop_last_msg_ns_.exchange(...)`, which returns the previous message's time, so the gap is
known exactly there. After 36's fix the callback runs in its own group, so it fires on time.
Log only gaps longer than `soft_stop_timeout_ns_`: those are the ones
`check_soft_stop_liveness()` reported.

**Change.** `rig_controller/src/controller_node.cpp`, `on_configure()`, the `soft_stop`
subscription, line 614. The `if` that logs `Soft stop connected` becomes three lines and an
`else if`:

```cpp
    soft_stop_subscription_ = create_subscription<std_msgs::msg::Bool>(
        "soft_stop", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool & msg) {
        if (soft_stop_last_msg_ns_.exchange(steady_now_ns()) == 0) {             // REMOVE
        const int64_t now_ns = steady_now_ns();                                  // NEW
        const int64_t previous_ns = soft_stop_last_msg_ns_.exchange(now_ns);     // NEW
        if (previous_ns == 0) {                                                  // NEW
          RCLCPP_INFO(get_logger(), "Soft stop connected");
        } else if (now_ns - previous_ns > soft_stop_timeout_ns_) {              // NEW
          RCLCPP_WARN(                                                           // NEW
            get_logger(), "Soft stop messages resumed after %.0f ms",           // NEW
            (now_ns - previous_ns) / 1e6);                                       // NEW
        }
        const bool was_stopped = soft_stopped_.exchange(msg.data);
        if (msg.data && !was_stopped) {
          RCLCPP_WARN(
                get_logger(), "Soft stop engaged: stopping the motion");
```

**Test (Claude),** in `test_controller_node.cpp` with `LogCapture`: publish every 50 ms, pause
400 ms, resume. Exactly one `resumed after` line, with a value between 400 and 600 ms. With no
pause, none.



## 49. The page's heartbeat margin

**Decision: from the journal, no code unless the data says so.** Since 2026-11-11 the server
logs every gap (`No page acknowledged for ...`, `_check_idle()` area of `web_server.py`).
Before the next change:

```bash
journalctl -u wavemaker@ladertanken -u oscillator@ladertanken --since 2026-11-11 | grep 'No page acknowledged'
```

- No gaps over 0.5 s in normal sessions: keep 1.5 s and close the item.
- Gaps of 0.5–1.5 s that didn't stop a wave: raise `ACK_TIMEOUT_S` to 1.0 s (2.0 s in total).
  Change the comment by it to say why.
- Waves stopped by gaps while someone was watching: find the cause first (browser, Wi-Fi), as
  on 2026-11-11.

## 19. Linear drives (lilletanken, mclab): set their units

**What to set, when each drive is reachable.** From the drive's scaling parameters in
IndraWorks:
- `drive_m_per_unit` from S-0-0076 (position data scaling) and S-0-0123 (feed constant).
- `drive_velocity_per_unit_per_s` from S-0-0044 (velocity data scaling).
- `drive_direction` from S-0-0055 (polarity).
- `max_velocity_rpm` from the axis' allowed speed in the drive's units, as done for the
  vertical oscillator (TODO 51, COMMISSIONING.md *The oscillator drive*).

Then delete the stale `min_position_m`/`max_position_m` keys. Check with
`play_dat <file> <rig> --dry-run` that the printed limits are plausible, before any move. Do the rig-agnostic configuration
([rig_agnostic_config_sketch.md](rig_agnostic_config_sketch.md)) first, so the
two rigs don't each copy a launch file.

## 61. Split `controller_node.cpp`

Sketched in [controller_node_split_sketch.md](controller_node_split_sketch.md) (2026-12-12),
which replaces the plan that was here (`git show 73e1744:sketches/remaining_items_sketch.md`).

## 80. `run.sh` refuses a `-dirty` tree

**Status (2026-12-12):** decided yes; sketched. **Next:** the change to `rpi/run.sh` (yours), then
the tests (Claude's), committed together: the tests fail without the change, and the hook runs
them.

**Problem.** The RPi5 ran `4728d8e-dirty` on 2026-12-03. A record then names a commit that
isn't what ran, so a result can't be traced back to its code. `run.sh` logs the commit
(line 34) but starts anyway. Per-session values no longer need a tracked edit: `WATER_DEPTH` and
the oscillator's centre (54) come from `/etc/default/`.

**What changes for the user.** With local changes on the Pi, the service doesn't start. The
journal says why:

```
hydrolab_rigs 4728d8e-dirty: refusing to start; commit or stash the changes (git status)
```

Both rig units have `Restart=no` (`rpi/wavemaker@.service:24`, `rpi/oscillator@.service:25`), so
the refusal shows once and the unit stays failed, with no restart loop.

**Decisions.**
1. **Refuse `unknown` too** (recommended). `unknown` means no repository or no git: no commit can
   be named either. On a Pi it never happens in normal use.
2. **No way to skip the check** (recommended). A skip variable left set in `/etc/default/` would
   switch the check off for good. At the rig, `git stash` (and `git stash pop` afterwards) or a
   commit on a branch does the same job and leaves a record.
3. **Untracked files don't count.** That is how `--dirty` already works. A new file isn't part of
   the build unless something tracked uses it, and that change shows as dirty.
4. **`run.sh` only.** `rpi/probe.sh:20` logs the same line, but the probe moves nothing, and its
   data carries the wavemaker's record. Change it later if the probe's own commit matters (78).
5. **Check before sourcing ROS.** This fails fast, and it fails before line 10 writes the
   oscillator's runtime file, so `refuse_if_busy.sh` sees nothing.

**Changes.** `rpi/run.sh`.
- After line 5 (the `ROS_DOMAIN_ID` check), before the `#Which oscillator runs` comment:

```bash
# What runs must be a commit (TODO 80): a tree with local changes, or none, names no tested code.
repo="$HOME/ros_ws/src/hydrolab_rigs"
commit=$(git -C "$repo" describe --always --dirty --exclude='*' 2>/dev/null) || commit=unknown
if [[ $commit == unknown || $commit == *-dirty ]]; then
  echo "hydrolab_rigs $commit: refusing to start; commit or stash the changes (git status)" >&2
  exit 1
fi
```

- Line 34 → the value from above, so it is the same commit as the one checked:

```bash
echo "hydrolab_rigs $commit"
```

**Tests** (Claude's), in `rig_controller/test/test_oscillator_centre.py`, *rpi/run.sh*
(line 109):
- The `run` fixture (114–142) makes `tmp_path/ros_ws/src/hydrolab_rigs` a git repository with
  one commit (`git -c user.name=t -c user.email=t@t commit`). The commit assertion at line 136
  then expects `hydrolab_rigs <its short hash>` instead of `hydrolab_rigs unknown`.
- New: a changed tracked file is refused (exit 1, the message on stderr, no `ros2 launch`); a
  staged change is refused too; an untracked file is not; and no repository is refused, with
  `unknown`.
- The six existing tests stay as they are.

**Docs.** `rpi/README.md`:
- *Which code ran* (line 193): local changes now stop the start; the `-dirty` mention goes.
- *Update* (line 104): before a `git pull`, `git status` must be clean.

**Check on the rig**, on both Pis before the change is pulled:
1. Check `git status` first. A Pi with local changes won't start after the pull, so commit them
   to a branch or stash them first.
2. After the pull and a restart, the journal shows `hydrolab_rigs <hash>`, with no `-dirty`.
3. Make a whitespace change in a tracked file and restart: the unit fails with the refusal, and
   nothing moves. `git checkout -- <file>`, restart: it runs.

## 60. The MGate driver's `test_driver` (corrected)

**Correction (2026-11-18).** The TODO entry said the Modbus layer is covered only by
`test_mapping`. That's wrong: `FakeMGate` (`rig_controller/test/fake_mgate.hpp`) is a real
Modbus/TCP server, so `MGateDriver` is tested end-to-end through `test_indradrive_actuator` and
`test_controller_node`. What only `test_driver` checks: registering a tag outside the area
throws, writing an input tag throws, and tags that straddle two registers decode correctly.

**Decision.** Move those three checks into `tests/test_mapping.cpp`, which needs no server for
the first two. For the straddling tags, check `process_image`'s decode directly if
`test_mapping` doesn't already. Then delete `tests/test_driver.cpp` and `tests/stub_server.py`
and the comment about them in `drivers/mgate5101_driver/CMakeLists.txt`. Keep `probe_map.py`
if it's still used against the real gateway. The priority is low.

## 52. `mgate_example`: step size, speed and limits; install it

**Problem.** `test_move()` has `kStepDeg = 5.0` and `kRpm = 10.0` fixed. On the vertical
oscillator that is 5 mm at 1.7 mm/s. The limits are `IndraDriveConfig`'s −550…500, so the
drive's own ±211 mm is the only backstop. The program is also not installed.

**Decisions.**
1. Add `--step`, `--speed`, `--min` and `--max`, all in tag units (deg/rpm or mm/(10 mm/min), as
   the drive reports).
   - `--step` defaults to 5 and may be negative (a move down first).
   - `--speed` defaults to 10 and is capped by `max_velocity_rpm` (50, the commissioning cap;
     `move_to()` already rejects anything faster).
2. **`--min`/`--max` are required with `--move`.** A missing limit is what makes −550…500 the
   only check today. The program refuses before enabling when `start + step` is outside them.
3. Install it (`install(TARGETS mgate_example DESTINATION lib/${PROJECT_NAME})`), so
   `ros2 run mgate5101_driver mgate_example ...` works.

**Changes.** `drivers/mgate5101_driver/examples/example_main.cpp`:
- `main()`'s option loop gains the four options. Parse them as doubles; there is a
  `parse_int` already, so add a `parse_double` next to it.
- `usage()` lists them.
- `test_move(IndraDrive&, double step, double speed)` replaces the constants. `dcfg.min_position`
  and `dcfg.max_position` come from `--min`/`--max`, so `move_to()` enforces them too.

Also `drivers/mgate5101_driver/CMakeLists.txt`: the `install` line.

**Test.** No unit test, because the program talks to a gateway. Check by hand:
- `--move` without `--min` is refused.
- A step outside the limits is refused before `enabling...`.
- `--step 50 --min -60 --max 60` on the vertical oscillator moves 50 mm and back.

## 65. Lint the Python

- `ruff check rig_controller/src rig_controller/test rig_web` with a new `ruff.toml` at the
  repository root (line length 100, as the files already use):

  ```toml
  line-length = 100

  [lint]
  select = ["E", "F", "W", "I", "B"]
  ```
- Fix or silence the first run's findings in one commit, then add it to the pre-push hook (58).
- `mypy` is not worth it yet: only some functions are typed.
