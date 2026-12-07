# Sketch: the open TODO items that had no sketch

What to code (or decide) for each open item in [TODO.md](../TODO.md) that had no design yet, and
why. Items 29, 30, 31, 32 and 36 are in [controller_fixes_sketch.md](controller_fixes_sketch.md),
54 in [oscillator_centre_sketch.md](oscillator_centre_sketch.md), and the long-term part of 43 in
[gain_estimation_sketch.md](gain_estimation_sketch.md).

**Status (2026-12-07):** open: 19, 45, 49, 52, 55, 56, 60, 61, 65, and 58's later part (CI).
56, 55 and 45 go into `controller_fixes` (TODO B1); their code blocks were rewritten on
2026-12-02 against `89ad9e4`, with the code around each change. Line numbers in
`controller_node.cpp`, `indradrive.cpp` and `indradrive_actuator.cpp` have since moved a few
lines; find each block by its function. 61, 60 and 52 have no code blocks yet (61 waits for B1;
60 and 52 are Claude's). The done items' sections (57–59, 62–64, 66, 67; 59 and 66 passed on
the rig on 2026-12-03) were dropped on 2026-12-07: read them with
`git show 80f4ed1:remaining_items_sketch.md`.

**No sketch, on purpose:**

| Item | Why |
|---|---|
| 43 | A rig session; its plan is in the TODO entry itself. |
| 46 | Drive tuning with the drive's owner, from about 2026-11-23. Options (1) and (2) are listed in the entry. |
| 50 | A rig check, postponed to 2027. The steps are in the entry. |
| 51 | Needs the experimenters' numbers. The formula and what to set are in the entry. |
| 53 | Only if the gateway's resends become a problem. Remedies are ordered in the entry. |

## Order

1. **56, 55, 45** on `controller_fixes` (TODO B1). 56 builds on 36's fix (controller_fixes_sketch
   section 1) and reuses `LogCapture` in `test_controller_node.cpp`; 55 and 45 are both about
   reading a drive fault from the journal.
2. **61** after `controller_fixes` is merged, so the move doesn't conflict with it.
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


## 45. A drive fault logs a burst of lifecycle errors

**Decision: option (b), plus one line from the controller.** Keep today's path: deactivate,
`ERROR`, then `on_error` releases. The unit test `DriverFaultReleasesResourcesAndAllowsReconfigure`
covers it, and the drive is released even without a lifecycle manager. With option (a),
releasing the drive would depend on the manager. The burst of errors stays, but the line before
it explains it.

**Change.** `rig_controller/src/controller_node.cpp`, `process_driver_fault()`, line 1400:

```cpp
    if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      RCLCPP_WARN(
        get_logger(), "Driver fault occurred but node is not active: %s", reason.c_str());
      return;
    }

    RCLCPP_ERROR(get_logger(), "Driver fault: %s", reason.c_str());
    RCLCPP_ERROR(                                                                         // NEW
      get_logger(),                                                                       // NEW
      "The lifecycle manager will now report this node as down; those errors follow "     // NEW
      "from this fault.");                                                                // NEW
    abort_active_goal();
    fault_transition_pending_.store(true);
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE);
  }
```

`ERROR`, not `INFO`, so `grep ERROR` (rpi/README *Troubleshooting*) shows it right under
`Driver fault:`.

**Docs (Claude):** `rpi/README.md`, *Troubleshooting*, a row: many `ERROR` lines and
`CRITICAL FAILURE ... IS DOWN` → search for `Driver fault:` first, the rest follows from it
(the F2026 example).

**Test (Claude):** `DriverFaultReleasesResourcesAndAllowsReconfigure` also checks that the line
is logged once, after `Driver fault:`.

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
`play_dat <file> <rig> --dry-run` that the printed limits are plausible, before any move. Do *Rig-agnostic configuration* (Planned features) first, so the
two rigs don't each copy a launch file.

## 61. Split `controller_node.cpp`

**Problem.** 1483 lines. `on_configure()` alone is about 490 lines, mostly reading and checking
parameters. The test includes the `.cpp` with `main` renamed
(`#define main controller_node_main`).

**Decision: extract the two pieces with their own logic, not a mechanical split.**
1. **`controller_config.{hpp,cpp}`.** A `ControllerConfig` struct and
   `ControllerConfig read_config(rclcpp_lifecycle::LifecycleNode &)`, holding everything
   `on_configure()` reads and validates, and throwing `std::invalid_argument` with today's
   messages. `on_configure()` already catches that and returns `FAILURE`, so the behaviour stays
   the same. `on_configure()` shrinks to "read config, build the actuator, create the
   interfaces". The parameter checks can then be tested without a lifecycle.
2. **`soft_stop_monitor.{hpp,cpp}`.** The subscription, its callback group, the liveness check
   and the logs from 36 and 56, behind `bool active() const`, `void check()` and
   `void reset()`. That is the safety-relevant part, and it becomes small enough to review on
   its own.
3. The goal execution stays in the node. It shares too much state (`goal_mutex_`, the worker)
   to move without changing behaviour.

**Changes.** The new files are added to the `controller_node` executable and the
`test_controller_node` target in `rig_controller/CMakeLists.txt`. The test keeps including
`controller_node.cpp`.

**Test.** All existing gtests pass unchanged. New: `test_controller_config.cpp`, one case per
rejected parameter, moved from `test_controller_node.cpp` where they exist there today.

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
