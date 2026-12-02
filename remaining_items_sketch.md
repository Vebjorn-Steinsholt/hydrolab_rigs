# Sketch: the open TODO items that had no sketch

What to code (or decide) for each open item in [TODO.md](TODO.md) that had no design yet, and
why. Items 29, 30, 31, 32 and 36 are in [controller_fixes_sketch.md](controller_fixes_sketch.md),
54 in [oscillator_centre_sketch.md](oscillator_centre_sketch.md), and the long-term part of 43 in
[gain_estimation_sketch.md](gain_estimation_sketch.md).

**Status (2026-12-02):** 57, 58 and 67 done. 59 and 66 coded and tested; their rig check is
left. 56, 55 and 45 are what is left of homework B1 (controller_fixes_sketch sections 2–4, items
29–32, are done on `controller_fixes`, uncommitted): their code blocks were rewritten on
2026-12-02 against `89ad9e4`, with the code around each change. Line numbers in
`controller_node.cpp`, `indradrive.cpp` and `indradrive_actuator.cpp` have since moved a few
lines; find each block by its function. The rest is not started; 61, 60 and 52 have no code
blocks yet (61 waits for B1; 60 and 52 are Claude's).

**No sketch, on purpose:**

| Item | Why |
|---|---|
| 43 | A rig session; its plan is in the TODO entry itself. |
| 46 | Drive tuning with the drive's owner, from about 2026-11-23. Options (1) and (2) are listed in the entry. |
| 50 | A rig check, postponed to 2027. The steps are in the entry. |
| 51 | Needs the experimenters' numbers. The formula and what to set are in the entry. |
| 53 | Only if the gateway's resends become a problem. Remedies are ordered in the entry. |

## Order

1. **59, 66, 58** before the next rig session. They tell you which code ran and when the file
   started, start the first run on time, and keep a broken commit from reaching the Pi.
2. **56** together with 36 (controller_fixes_sketch section 1). Both touch the soft stop
   subscription, and 56 reuses `LogCapture` in `test_controller_node.cpp`.
3. **55, 45** together. Both are about reading a drive fault from the journal.
4. **61** after 29, 30, 31, 32, 36 and 56 are merged, so the move doesn't conflict with them.
5. The rest when convenient.

## 59. Record which code played each run

**Status (2026-12-02, committed in `616cfa9`): coded and tested; docs done 2026-12-02
(uncommitted); the rig check to do.** In: `rig_limits.source_commit()` (moved from `motion_files`; `generate_waves`, `transfer_function`
and `test_generate_waves` follow it), `run.sh` echoes `hydrolab_rigs <commit>` before the launch
(`test_oscillator_centre` checks it), and `play_dat` writes `PlayRecord` from `main()`: header,
`upright`, `file t0`, and per goal `sent` and its end (`SUCCEEDED`, `rejected`, `CTRL-C`, ...),
closed in `finally`. Tests in `test_play_dat.py`: the record's header, lines readable before
`close()`, `WARNING` first when dirty, `-2` for a second record in the same second, no record
on `--dry-run`; against `fake_controller.py`, two runs give `sent`/`SUCCEEDED` each and one
`file t0`, and Ctrl-C keeps run 0's `sent` and adds `CTRL-C`. Still to do: the rig check (homework.md).

**Problem.** `play_dat` writes nothing to disk, and the controller doesn't log its version. On
2026-11-17 the late starts came from one version of `play_dat`, but no record of the session
says which version was on the Pi.

**Decisions.**
1. `play_dat` writes a record next to the motion file:
   `<file stem>_played_<YYYYmmdd-HHMMSS>.txt`. It is a new file each time, so a replay doesn't
   overwrite the first record. Two plays in the same second get `-2`, `-3`, ...
2. The record holds the commit, the command, the namespace and limits used, the upright call's
   result (66), and one line per goal event: run index, kind, event (`sent`, `SUCCEEDED`,
   `ABORTED`, `rejected`, `Ctrl-C`, ...) and the wall time (`time.time()`, ISO with ms). The send
   times are what the timeline in `transfer_function` (88363ba) estimates, so they can be
   compared with them later.
   - A `file t0` line with the wall time of the file's time 0 (`t0_s` in `play()` converted to
     `time.time()`, ISO with ms and as epoch seconds). The probe's stamps are on the same clock
     (the RPi4 follows the RPi5 by chrony), so the probe export (wave_probe_sketch.md,
     item 1) can put the file's start at time 0. On 2026-12-01 the probe needed a manual
     `--offset-s`, found by cross-correlation with WP1.
   - **`file t0` is not a header line.** `t0_s` is known only once the first goal is sent
     (`play_dat.py:349-350`), and `play()` sets it again for every run that is not on the
     timeline (`--runs 0,3` starts a new timeline at run 3). So the line is written each time
     `t0_s` is set. The probe export takes the first one and warns if there are more.
3. **`-dirty` warns, it doesn't refuse.** A Pi with a local edit can still be needed in a
   session. The warning goes on the first line of the record and of the terminal output.
4. `run.sh` logs the commit to the journal before `exec`. Then the controller's version is in
   the journal as well.
5. **`source_commit()` moves to `rig_limits.py`.** Reusing it from `motion_files` is not
   possible: `motion_files` imports `play_dat` (`motion_files.py:48`), so the import would be
   circular.

**The code:** `PlayRecord`, `wall_iso()` and `GOAL_STATUS` in `play_dat.py`, called from `play()`
and `main()`; `source_commit()` in `rig_limits.py`; the commit line in `rpi/run.sh`. The
changes and tests as sketched: `git show 616cfa9:remaining_items_sketch.md`, section 59.

**Docs** (done): README *Check and play*, *The record*; rpi/README *Troubleshooting*, *Which
code ran*.

## 66. Upright before the first file goal; log the blend

**Status (2026-12-02, committed in `616cfa9`): coded and tested; the rig check to do.** In: `play_dat.return_to_upright()` returns `(code, text)`, called in `play()` before the
first goal, its text in the record's `upright` line; the blend log in `prepare_goal()`. Tests:
`LogCapture` in `test_controller_node.cpp` (one blend line at 50 mm, none without a blend);
in `test_play_dat.py` against `fake_controller.py`, the upright call (`requester 'play_dat'`)
comes before the first goal, and `--refuse-upright` (new in the fake) gives exit code 3 and
no goal.

**Problem** (2026-12-01, `~/wave_sessions/2026-12-01_check4`). After `systemctl stop/start
wavemaker@ladertanken` the flap stood at −7.35 mm: the drive is disabled while the service is
down, and the IndraDrive wavemaker is not homed on activation (`on_activate()` only starts the
actuator). The first goal of `check4.dat` therefore started more than
`return_to_upright_default_tolerance_m` (2 mm) from its first position, and `prepare_goal()`
blended it in over `return_to_upright_min_duration_s` (1.0 s). Run 0 played 1.0 s late; the
later runs were on time. Nothing in the journal showed it: the controller logs no goals.

**Decisions.**
1. **`play_dat` returns the flap to upright before the first goal,** with the controller's
   `return_to_upright` service (`rig_interfaces/srv/ReturnToUpright`, as `rig_web` calls it at
   `web_server.py:414-429`: `requester='play_dat'`, `tolerance=0.0` for the controller's
   default). Not on activation: moving the flap on its own when the service starts would
   surprise people at the tank.
2. **The call waits up to 60 s** (`UPRIGHT_TIMEOUT_S`, as `RETURN_TIMEOUT_S` in
   `web_server.py:59`), not `SERVER_TIMEOUT_S` (5 s): a 0.2 m offset alone takes
   1.875 · 0.2 / 0.1 = 3.75 s, and the controller adds a 2 s margin before it reports `TIMEOUT`.
3. **The controller logs every blend** at INFO in `prepare_goal()`, when `blend_duration > 0`:
   `Blending 7.4 mm over 1.0 s into the goal`. Logged after `accept_peak()`, so a goal rejected
   by the later checks doesn't leave a blend line in the journal.
4. The blend stays: it is what keeps a goal from jumping when the flap is off its first position.

**The code:** `return_to_upright()` and `UPRIGHT_TIMEOUT_S` in `play_dat.py`; the blend log in
`prepare_goal()` (`controller_node.cpp`); `LogCapture` in `test_controller_node.cpp`;
`--refuse-upright` in `fake_controller.py`. The changes and tests as sketched:
`git show 616cfa9:remaining_items_sketch.md`, section 66.

**Check on the rig.** Restart the service, play a short file: the journal shows the upright
call and no blend line, and `transfer_function` gives run 0 the same lag as the others.

## 67. Warn when the walk may have locked a period off

**Done 2026-12-02 (`616cfa9`):** `late_by_run()` and `late_warning()` in `transfer_function.py`
warn when a run's `late` is outside −30..200 ms (`LATE_EARLY_S`, `LATE_MAX_S`), with a note when
every run is regular. Not the TODO's step-between-runs rule: on check4 the steps were all below
T/4. Warns on check4 run 1 (runs 1, 3–6), quiet on check3. Tests in `test_transfer_function.py`
(5 new, `write_record(..., first_late_s=)` rebuilds check4).

## 58. Run all tests automatically

**Done 2026-12-02 (`616cfa9`):** `.githooks/pre-push` runs the Python tests of `rig_controller`,
`rig_web` and `wave_probe` (408 in about 1 min from a fresh shell); `ament_add_pytest_test`
registers `rig_controller`'s and `rig_web`'s in `colcon test`; LAB_PERSONNEL *Tests* says how to
enable the hook (`git config core.hooksPath .githooks`, once per clone).

**Later, CI:** `.github/workflows/test.yml` on `ros:jazzy-ros-base`, running
`rosdep install --from-paths . -y`, `colcon build`, then `colcon test` and
`colcon test-result --verbose`. Do this only if the hook isn't enough, for example once someone
else pushes too.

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

## 55. Units in the `Drive status` line

**Problem.** `IndraDrive::describe()` prints `deg` and `rpm`, but on the vertical oscillator the
values are mm and 10 mm/min.

**Decision.** Put the labels in `IndraDriveConfig`, not in `describe()`'s signature.
`IndraDriveActuator` sets them where it fills `drive_config`. Then `describe()`'s other callers
(`IndraDrive::enable()`'s error text, `mgate_example`) need no change and also get the right
units. Linear drives get `"mm"` and `"10 mm/min"`, as decided 2026-11-12. Only the labels
change, not the values: `position_deg()` and `velocity_rpm()` already return the drive's own
units.

**Change 1.** `drivers/mgate5101_driver/include/mgate/indradrive.h`, `struct IndraDriveConfig`,
line 68. `<string>` is already included (the struct has a `std::string` at line 60).

```cpp
    double min_position = -550.0;
    double max_position = 500.0;
    double max_velocity_rpm = 100.0;
    double in_position_tol_deg = 0.1;  // S-0-0057 position window
    // Labels for describe(); the values are in the drive's own units.   // NEW
    std::string position_unit = "deg";                                   // NEW
    std::string velocity_unit = "rpm";                                   // NEW

    int step_timeout_ms = 10000;  // per state-machine step in enable()/disable()
};
```

(After controller_fixes_sketch section 2, `disable_timeout_ms` is under `step_timeout_ms`.
That doesn't affect this change.)

**Change 2.** `drivers/mgate5101_driver/src/indradrive.cpp`, `IndraDrive::describe()`, line 87.
Each fixed unit in the format string becomes `%s`, with an argument after the value:

```cpp
std::string IndraDrive::describe() const {
    const std::uint16_t sw   = status_word();
    const std::uint32_t diag = diag_number();
    static const char* const kReady[] = {"--", "bb", "Ab", "AF"};

    char buf[200];
    std::snprintf(buf, sizeof(buf),
                  "SW=0x%04X %s %s%s%s%s pos=%10.4f %s vel=%9.4f %s diag=%X%04X slave=%s",   // CHANGED: deg -> %s, rpm -> %s
                  sw, in_operating_mode(sw) ? "OM" : "PM", kReady[(sw >> 14) & 0x3u],
                  (sw & indra_sw::kClass1Error) ? " ERROR" : "",
                  (sw & indra_sw::kClass2Warning) ? " warn" : "",
                  (sw & indra_sw::kTargetReached) ? " inpos" : "",
                  position_deg(), cfg_.position_unit.c_str(),                                  // CHANGED
                  velocity_rpm(), cfg_.velocity_unit.c_str(),                                  // CHANGED
                  static_cast<unsigned>((diag >> 16) & 0xFu), static_cast<unsigned>(diag & 0xFFFFu),
                  slave_live() ? "live" : "DOWN");
    return buf;
}
```

The line `(sw & indra_sw::kTargetReached) ? " inpos" : "", position_deg(), velocity_rpm(),`
is split into the three lines above. 200 characters are still enough: the longest line is
about 110.

**Change 3.** `rig_controller/src/indradrive_actuator.cpp`, the constructor, line 116. The
linear branch, which already exists, sets the labels:

```cpp
  mgate::IndraDriveConfig drive_config;
  drive_config.profibus_address = profibus_address;
  if (scale_.angular) {
    drive_config.min_position = node.get_parameter("min_position_deg").as_double();
    drive_config.max_position = node.get_parameter("max_position_deg").as_double();
  } else {
    const double a = scale_.to_drive(node.get_parameter("travel_minimum_m").as_double());
    const double b = scale_.to_drive(node.get_parameter("travel_maximum_m").as_double());
    drive_config.min_position = std::min(a, b);
    drive_config.max_position = std::max(a, b);
    // The vertical oscillator's T2 tags (COMMISSIONING.md). Check them for item 19's drives.   // NEW
    drive_config.position_unit = "mm";                                                          // NEW
    drive_config.velocity_unit = "10 mm/min";                                                   // NEW
  }
  drive_config.max_velocity_rpm = node.get_parameter("max_velocity_rpm").as_double();
```

**Test (Claude),** in `test_indradrive_actuator.cpp`: a linear actuator's `status()` (which
returns `describe()`) contains `mm` and `10 mm/min` and not `deg`. The angular default still
says `deg` and `rpm`.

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

## 62–65. Housekeeping

- **62. Sketches name functions.** Done 2026-12-02 (uncommitted): the sentence is in TODO's
  intro.
- **63. Docs entry point.** Done 2026-12-02 (uncommitted): README *Contents* has the table of
  every document and who it is for. The sketches stay in the root.
- **64. Leftovers.** Done 2026-12-02 (uncommitted): `carriage_bringup/` removed, `.pytest_cache/`
  in `.gitignore`, the `OPPSTART.md` and `compile_commands.json` entries dropped.
- **65. Lint the Python.**
  - `ruff check rig_controller/src rig_controller/test rig_web` with a new `ruff.toml` at the
    repository root (line length 100, as the files already use):

    ```toml
    line-length = 100

    [lint]
    select = ["E", "F", "W", "I", "B"]
    ```
  - Fix or silence the first run's findings in one commit, then add it to the pre-push hook (58).
  - `mypy` is not worth it yet: only some functions are typed.
