# Sketch: the open TODO items that had no sketch

What to code (or decide) for each open item in [TODO.md](TODO.md) that had no design yet, and
why. Items 29, 30, 31, 32 and 36 are in [controller_fixes_sketch.md](controller_fixes_sketch.md),
54 in [oscillator_centre_sketch.md](oscillator_centre_sketch.md), and the long-term part of 43 in
[gain_estimation_sketch.md](gain_estimation_sketch.md).

**Status (2026-12-02):** 57 and 58 done; 59 and 66 coded and tested, not yet checked on the
rig (see their sections); 67 done; the rest not started. Checked
against `master` at `9ac7b46`; 59, 66 and 58 again on 2026-12-01 at `1c0794f`, with line
numbers and the code around each change. Each change names the function or block it goes in
(item 62); line numbers hold for the commit given.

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

**Status (2026-12-02, uncommitted on top of `bf0d19b`): coded and tested; docs and the rig
check to do.** In: `rig_limits.source_commit()` (moved from `motion_files`; `generate_waves`, `transfer_function`
and `test_generate_waves` follow it), `run.sh` echoes `hydrolab_rigs <commit>` before the launch
(`test_oscillator_centre` checks it), and `play_dat` writes `PlayRecord` from `main()`: header,
`upright`, `file t0`, and per goal `sent` and its end (`SUCCEEDED`, `rejected`, `CTRL-C`, ...),
closed in `finally`. Tests in `test_play_dat.py`: the record's header, lines readable before
`close()`, `WARNING` first when dirty, `-2` for a second record in the same second, no record
on `--dry-run`; against `fake_controller.py`, two runs give `sent`/`SUCCEEDED` each and one
`file t0`, and Ctrl-C keeps run 0's `sent` and adds `CTRL-C`. Still to do: the *Docs* below,
and the rig check (homework.md).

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

**Changes.** Line numbers at `1c0794f`.

1. **`source_commit()`: from `motion_files.py:247-261` to `rig_limits.py`.** Paste it unchanged
   and add `import subprocess` next to `import os` (`rig_limits.py:12`). Its `source_dir.txt`
   lookup still works, because `rig_limits.py` is installed in the same `lib/` folder
   (`CMakeLists.txt:84-91`). In `motion_files`, add `import rig_limits` and change
   `write_record` (`:277`) to `rig_limits.source_commit()`.

2. **`PlayRecord`: new, in `play_dat.py` after `print_table()` (ends at `:286`).** It needs no
   ROS, so it can be tested on its own. Imports: `from datetime import datetime`, `import shlex`.

   ```python
   GOAL_STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


   def wall_iso(t: float) -> str:
       return datetime.fromtimestamp(t).astimezone().isoformat(timespec='milliseconds')


   class PlayRecord:
       """<stem>_played_<YYYYmmdd-HHMMSS>.txt next to the .dat; flushed after every line."""

       def __init__(self, dat_path: str, argv: list[str], limits, lim: dict):
           stem = os.path.splitext(dat_path)[0]
           stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
           for n in range(1, 100):                       # two plays in one second
               self.path = f'{stem}_played_{stamp}{"" if n == 1 else f"-{n}"}.txt'
               try:
                   self._f = open(self.path, 'x')
                   break
               except FileExistsError:
                   continue
           self.commit = rig_limits.source_commit()
           if self.commit.endswith('-dirty'):
               self.line(f'WARNING      local changes on this computer: {self.commit}')
           self.line(f'played       {datetime.now().astimezone().isoformat(timespec="seconds")}')
           self.line(f'command      play_dat {shlex.join(argv[1:])}')
           self.line(f'folder       {os.getcwd()}')
           self.line(f'commit       {self.commit}')
           self.line(f'namespace    {limits.namespace if limits else "-"}')
           self.line(f'limits       upright {lim["upright_m"]} m, {lim["min_m"]}..{lim["max_m"]} m, '
                     f'{lim["max_velocity_mps"]} m/s')

       def line(self, text: str):
           self._f.write(text + '\n')
           self._f.flush()                               # a Ctrl-C keeps what was played

       def file_t0(self, wall_s: float):
           self.line(f'file t0      {wall_iso(wall_s)}  {wall_s:.3f}')

       def goal(self, run, event: str, wall_s: float):
           self.line(f'run {run.index:<3} {run.kind:<9} {event:<9} {wall_iso(wall_s)}')

       def close(self):
           self._f.close()
   ```

   The labels are padded to 13 characters, as in `motion_files.write_record`
   (`motion_files.py:273-282`), so both records read the same way.

3. **`play()`.** Line numbers here are in the working copy of 2026-12-01, with 66's changes and
   `PlayRecord` already in (`play()` starts at `:376`); find each place by the unchanged lines
   around it. Six insertions, top to bottom:

   a. **`return_to_upright()` gives back its text** (`:354-373`), so the record can say why an
      upright failed. Return `(code, text)` at each `return`:

      ```python
      -def return_to_upright(node) ->int:
      +def return_to_upright(node) -> tuple[int, str]:
      ...
               node.get_logger().error('no return_to_upright service')
      -        return 3
      +        return 3, 'no return_to_upright service'
      ```

      and the same for the other three returns (`:368`, `:371`, `:373`), with the text that is
      logged there.

   b. **The signature** (`:376-377`):

      ```python
       def play(runs: list[Run], sample_interval_s: float, rig: str, ros_args: list[str],
      -         limits=None) -> int:
      +         limits=None, record=None) -> int:
      ```

   c. **Before the `try`** (`:387`):

      ```python
           goal_handle = None
      +    current = None                  # the run whose goal is out, for the Ctrl-C line
           try:
      ```

   d. **The upright call** (`:394-396`), replacing 66's three lines:

      ```python
               if limits is not None:
                   cross_check_limits(node, limits)
      -        code = return_to_upright(node)
      +        code, text = return_to_upright(node)
      +        if record:
      +            record.line(f'upright      {text}')
               if code:
                   return code
               t0_s, previous = None, None
      ```

   e. **Sending the goal** (`:413-417`):

      ```python
               goal.sample_interval = sample_interval_s
               sent_s = time.monotonic()
      +        sent_wall_s = time.time()
               future = client.send_goal_async(goal)
               if not on_timeline:                             # the timeline starts here
                   t0_s = sent_s - run.start_sample * sample_interval_s
      +            if record:
      +                record.file_t0(sent_wall_s - run.start_sample * sample_interval_s)
      +        if record:
      +            record.goal(run, 'sent', sent_wall_s)
               previous = run
      +        current = run
               rclpy.spin_until_future_complete(node, future)
      ```

      `file_t0` is inside the `if not on_timeline:` block: it is written every time `t0_s` is
      set, not once.

   f. **The two outcomes** (`:420-429`):

      ```python
               if goal_handle is None or not goal_handle.accepted:
      +            if record:
      +                record.goal(run, 'rejected', time.time())
                   node.get_logger().error(f'run {run.index}: goal rejected, see the controller log')
                   return 4
      ...
               status = response.status if response is not None else GoalStatus.STATUS_UNKNOWN
      +        if record:
      +            record.goal(run, GOAL_STATUS.get(status, str(status)), time.time())
               if status != GoalStatus.STATUS_SUCCEEDED:
      ```

      The `...` is `:423-425` (`get_result_async` and the spin), unchanged.

   g. **Ctrl-C** (`:432-436`):

      ```python
           except KeyboardInterrupt:
               if goal_handle is not None:
      +            if record:
      +                record.goal(current, 'Ctrl-C', time.time())
                   cancel = goal_handle.cancel_goal_async()
      ```

4. **`main()`** (`play_dat.py:525-528` at `1c0794f`; `:616-619` in the working copy), the last lines before `if __name__`.

   ```python
       if any(issues.values()):
           print('not playing: fix the problems above (nothing moved)', file=sys.stderr)
           return 1
   -   return play(selected, sample_interval_s, args.rig, with_namespace(argv, limits), limits)
   +   record = PlayRecord(args.file, argv, limits, lim)
   +   if record.commit.endswith('-dirty'):
   +       print(f'WARNING: local changes ({record.commit})', file=sys.stderr)
   +   print(f'record {record.path}')
   +   try:
   +       return play(selected, sample_interval_s, args.rig, with_namespace(argv, limits),
   +                   limits, record)
   +   finally:
   +       record.close()
   ```

   `--dry-run` (`:523-524`) and refused files return before this, so they write no record.

5. **`rpi/run.sh:35`**, before the `exec` comment:

   ```bash
   +echo "hydrolab_rigs $(git -C "$HOME/ros_ws/src/hydrolab_rigs" describe --always --dirty --exclude='*' 2>/dev/null || echo unknown)"
    # exec: systemd's SIGINT must reach ros2 launch, not bash.
   ```

   The `|| echo unknown` is inside `$( )`, so `set -eo pipefail` (`:2`) can't stop the script.

**Tests** (`test_play_dat.py`). Without ROS:
- `PlayRecord(tmp_path / 'a.dat', ...)` writes `commit` and one line per `goal()` call, readable
  before `close()`.
- With `monkeypatch.setattr(pd.rig_limits, 'source_commit', lambda: 'abc-dirty')`, the first
  line starts with `WARNING`.
- Two `PlayRecord`s in the same second get two paths (`-2` on the second).
- `--dry-run` writes nothing: extend `test_main_dry_run_ok` (`:496`) with
  `assert not list(tmp_path.glob('*_played_*'))`.

With the fake controller (the fixture from 66):
- Two runs give `sent` and `SUCCEEDED` for each, and one `file t0`.
- Ctrl-C: patch `record.goal` to raise `KeyboardInterrupt` on run 0's `SUCCEEDED`; the file
  still has run 0's `sent` line.

**Docs.** README *Check and play*: where the record is and what it holds. rpi/README
*Troubleshooting*: `journalctl -u wavemaker@ladertanken | grep hydrolab_rigs` shows the version
that ran.

## 66. Upright before the first file goal; log the blend

**Status (2026-12-02, uncommitted on top of `bf0d19b`): coded and tested; the rig check to
do.** In: `play_dat.return_to_upright()` returns `(code, text)`, called in `play()` before the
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

**Changes.** Line numbers at `1c0794f` (the uncommitted 36 edit at `controller_node.cpp:628`
shifts nothing).

1. **`play_dat.py:61`**, constants:

   ```python
   SERVER_TIMEOUT_S = 5.0
   +UPRIGHT_TIMEOUT_S = 60.0   # as RETURN_TIMEOUT_S in web_server.py
   ```

2. **`return_to_upright()`: new, in `play_dat.py`** between `goal_time_s()` (ends at `:302`)
   and the `# ---- ROS (goals)` line. It returns the text too, for the record (59).

   ```python
   def return_to_upright(node) -> tuple[int, str]:
       """Call the controller's return_to_upright once: (0 or 3, what to log and record)."""
       import rclpy
       from rig_interfaces.srv import ReturnToUpright
       client = node.create_client(ReturnToUpright, 'return_to_upright')
       if not client.wait_for_service(timeout_sec=SERVER_TIMEOUT_S):
           text = 'no return_to_upright service'
       else:
           future = client.call_async(
               ReturnToUpright.Request(requester='play_dat', tolerance=0.0))
           rclpy.spin_until_future_complete(node, future, timeout_sec=UPRIGHT_TIMEOUT_S)
           response = future.result()
           if response is None:
               text = f'no reply from return_to_upright in {UPRIGHT_TIMEOUT_S:.0f} s'
           elif response.status != ReturnToUpright.Response.SUCCESS:
               text = f'return_to_upright: status {response.status}: {response.message}'
           else:
               text = f'SUCCESS at {response.final_position:.4f} m'
               node.get_logger().info(f'upright: {text}')
               return 0, text
       node.get_logger().error(text)
       return 3, text
   ```

   The name is relative, so the `__ns` remap from `with_namespace()` applies, as for
   `move_<rig>`.

3. **`play()`, `play_dat.py:323-326`:**

   ```python
           if limits is not None:
               cross_check_limits(node, limits)
   +       code, text = return_to_upright(node)
   +       if code:
   +           return code
           t0_s, previous = None, None
   ```

   (59 adds the record line here.) Nothing for `--dry-run`: `main()` returns at `:523-524`
   before `play()`. A Ctrl-C during the call ends in the existing `except KeyboardInterrupt`
   (`:365`) with 130, since `goal_handle` is still `None`; the controller finishes the short
   return on its own.

4. **`prepare_goal()`, `controller_node.cpp:842-852`:**

   ```cpp
         const double blend_duration = distance <= return_default_tolerance_m_ ? 0.0 :
           std::max(
           kQuinticPeakVelocityFactor * distance / return_max_velocity_mps_,
           return_min_duration_s_);
         pregenerated_.configure(goal.positions, goal.sample_interval, start_position, blend_duration);
         if (!std::isfinite(pregenerated_.duration())) {
           RCLCPP_WARN(get_logger(), "Pregenerated trajectory duration is not finite");
           return false;
         }
   -     return accept_peak(pregenerated_.peak_velocity(), pregenerated_.peak_acceleration());
   +     if (!accept_peak(pregenerated_.peak_velocity(), pregenerated_.peak_acceleration())) {
   +       return false;
   +     }
   +     if (blend_duration > 0.0) {
   +       RCLCPP_INFO(get_logger(), "Blending %.1f mm over %.1f s into the goal",
   +         distance * 1e3, blend_duration);
   +     }
   +     return true;
   ```

**Tests.**
- **Log capture**, `test_controller_node.cpp`, anonymous namespace. Build it once to keep every
  line, not as the single `atomic<bool>` in controller_fixes_sketch section 1, since 36, 56, 45
  and 66 all need it. The output handler is a plain function pointer, so the state is static:

  ```cpp
  struct LogCapture {
    static inline std::mutex mutex;
    static inline std::vector<std::string> lines;
    static inline rcutils_logging_output_handler_t previous = nullptr;
    LogCapture() { lines.clear(); previous = rcutils_logging_get_output_handler();
                   rcutils_logging_set_output_handler(&handle); }
    ~LogCapture() { rcutils_logging_set_output_handler(previous); }
    static void handle(const rcutils_log_location_t * loc, int severity, const char * name,
                       rcutils_time_point_value_t t, const char * format, va_list * args) {
      va_list copy; va_copy(copy, *args);
      char text[1024]; vsnprintf(text, sizeof text, format, copy); va_end(copy);
      { std::lock_guard<std::mutex> lock(mutex); lines.emplace_back(text); }
      previous(loc, severity, name, t, format, args);
    }
    static int count(const std::string & part) { /* lock, count lines containing part */ }
  };
  ```

- Extend `PregeneratedGoalBlendsFromMeasuredPosition` (`:498`; flap at 0.30, goal from 0.25):
  `count("Blending 50.0 mm") == 1`.
- Extend `PregeneratedActionCompletesAndKeepsActuatorEnabled` (`:458`; flap and goal at 0.25):
  `count("Blending") == 0`.
- **`test_play_dat.py` needs a fake controller fixture.** `play()` has no tests today
  (docstring, `:5-6`):

  ```python
  @pytest.fixture
  def fake_controller(monkeypatch):
      pytest.importorskip('rclpy')
      monkeypatch.setenv('ROS_DOMAIN_ID', str(random.randint(100, 200)))
      proc = subprocess.Popen([sys.executable, FAKE, '--ros-args', '-r', '__ns:=/t'])
      yield ['--ros-args', '-r', '__ns:=/t']
      proc.send_signal(signal.SIGINT)
      proc.wait(10)
  ```

  - `play()` returns 0, and the fake's log shows `requester 'play_dat'` before the goal.
  - A refused upright stops before any goal: the fake returns `BUSY` only while a goal runs,
    so add a `--refuse-upright` flag to `fake_controller.py`, checked at the top of
    `_return_to_upright` (`:160`). Expect exit code 3 and no goal sent.

**Check on the rig.** Restart the service, play a short file: the journal shows the upright
call and no blend line, and `transfer_function` gives run 0 the same lag as the others.

## 67. Warn when the walk may have locked a period off

**Done 2026-12-02 (uncommitted):** `late_by_run()` and `late_warning()` in `transfer_function.py`
warn when a run's `late` is outside −30..200 ms (`LATE_EARLY_S`, `LATE_MAX_S`), with a note when
every run is regular. Not the TODO's step-between-runs rule: on check4 the steps were all below
T/4. Warns on check4 run 1 (runs 1, 3–6), quiet on check3. Tests in `test_transfer_function.py`
(5 new, `write_record(..., first_late_s=)` rebuilds check4).

## 58. Run all tests automatically

**Done 2026-12-02 (uncommitted):** `.githooks/pre-push` runs the Python tests of `rig_controller`,
`rig_web` and `wave_probe` (408 in about 1 min from a fresh shell); `ament_add_pytest_test`
registers `rig_controller`'s and `rig_web`'s in `colcon test`; LAB_PERSONNEL *Tests* says how to
enable the hook (`git config core.hooksPath .githooks`, once per clone).

**Later, CI:** `.github/workflows/test.yml` on `ros:jazzy-ros-base`, running
`rosdep install --from-paths . -y`, `colcon build`, then `colcon test` and
`colcon test-result --verbose`. Do this only if the hook isn't enough, for example once someone
else pushes too.

## 56. Log when soft stop messages resume

**Problem.** A gap is logged when it starts but not when it ends, so the journal can't show how
long it was.

**Decision.** Log the recovery in the subscription callback, not in
`check_soft_stop_liveness()`. The callback already does
`soft_stop_last_msg_ns_.exchange(steady_now_ns())`, and its return value is the previous
message's time, so the gap is known exactly there. After 36's fix the callback runs in its own
group, so it fires on time. Log only gaps longer than `soft_stop_timeout_ns_`, which are the
ones `check_soft_stop_liveness()` reported.

**Change.** `controller_node.cpp`, the `soft_stop` subscription's lambda in `on_configure()`:

```cpp
const int64_t now = steady_now_ns();
const int64_t previous = soft_stop_last_msg_ns_.exchange(now);
if (previous == 0) {
  RCLCPP_INFO(get_logger(), "Soft stop connected");
} else if (now - previous > soft_stop_timeout_ns_) {
  RCLCPP_WARN(get_logger(), "Soft stop messages resumed after %.0f ms", (now - previous) / 1e6);
}
```

**Test** (`test_controller_node.cpp`, reusing `LogCapture` in `test_controller_node.cpp`). Publish at 50 ms, pause
400 ms, then resume. Expect exactly one `resumed after` line, with a value between 400 and
600 ms. With no pause, expect none.

## 55. Units in the `Drive status` line

**Problem.** `IndraDrive::describe()` prints `deg` and `rpm`, but the vertical oscillator's
values are mm and 10 mm/min.

**Decision.** Put the labels in `IndraDriveConfig` (`position_unit = "deg"`,
`velocity_unit = "rpm"`), not in `describe()`'s signature. `IndraDriveActuator` sets them where
it fills `drive_config` from `drive_motion`. That way `describe()`'s callers
(`IndraDrive::enable()`'s error text, `mgate_example`) stay unchanged and get the right units
too. Use `"mm"` and `"10 mm/min"` for linear drives, as decided 2026-11-12. Change labels only,
not values: `position_deg()`/`velocity_rpm()` already return tag units.

**Changes.**
- `drivers/mgate5101_driver/include/mgate/indradrive.h`, `IndraDriveConfig`: the two
  `std::string` fields.
- `drivers/mgate5101_driver/src/indradrive.cpp`, `describe()`: `%s` for the two units, from
  `cfg_`.
- `rig_controller/src/indradrive_actuator.cpp`, where `drive_config` is filled: set them when
  `drive_motion` is `linear`.

**Test** (`test_indradrive_actuator.cpp`). A linear actuator's `IndraDriveActuator::status()`, which
returns `describe()`, contains `mm` and `10 mm/min` and not `deg`. The angular default still
says `deg` and `rpm`.

## 45. A drive fault logs a burst of lifecycle errors

**Decision: option (b), plus one line from the controller.** Keep today's path: deactivate,
`ERROR`, then `on_error` releases. The unit test `DriverFaultReleasesResourcesAndAllowsReconfigure`
covers it, and it releases the drive even with no lifecycle manager. Option (a) would make
releasing the drive depend on the manager. The burst then stays, but it is announced.

**Changes.**
- `controller_node.cpp`, `process_driver_fault()`: after `Driver fault: %s`, log once:
  `The lifecycle manager will now report this node as down; those errors follow from this fault.`
- `rpi/README.md`, *Troubleshooting*: a row "many `ERROR` lines, `CRITICAL FAILURE ... IS DOWN`
  → search for `Driver fault:` first; the rest follows from it", with the F2026 example.

**Test.** Extend `DriverFaultReleasesResourcesAndAllowsReconfigure`: the follow-up line is
logged once, after `Driver fault:`. It uses `LogCapture` in `test_controller_node.cpp`.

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

- **62. Sketches name functions.** No code. Say it in the TODO intro: "Sketches name the
  function or block each change goes in; line numbers are hints with their commit." This
  sketch follows it.
- **63. Docs entry point.** In README *Contents*, a table with one line per doc and who it's
  for:
  - README: users;
  - STARTUP: before each session;
  - COMMISSIONING: rig history and checks;
  - LAB_PERSONNEL: configuration and internals;
  - OSCILLATOR: the sloshing rig;
  - rpi/README and windows/README: the computers;
  - TODO and `*_sketch.md`: open work.

  Moving the sketches to `docs/sketches/` is optional. Their links from TODO.md and git
  history (`git show <commit>:<path>`) would need the new path.
- **64. Leftovers.**
  - `rmdir carriage_bringup/launch carriage_bringup` (untracked, empty).
  - Add `.pytest_cache/` to `.gitignore`.
  - Drop the `.gitignore` entries `OPPSTART.md` and `drivers/mgate5101_driver/compile_commands.json`
    (neither file exists).
- **65. Lint the Python.**
  - `ruff check rig_controller/src rig_controller/test rig_web` with a `ruff.toml`:
    line length 100, the style the files already use, and rules `E,F,W,I,B`.
  - Fix or silence the first run's findings in one commit, then add it to the pre-push hook (58).
  - `mypy` is not worth it yet: only some functions are typed.
