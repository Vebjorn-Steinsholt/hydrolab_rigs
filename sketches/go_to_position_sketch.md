# Sketch: go to position (TODO B2, steps 1–4)

An action `go_to_position` that moves a rig to an absolute position with a given maximum
velocity and acceleration, for CLI users. The behaviour, the interface and the reasons for an
action are in *The design* at the end (moved from TODO.md on 2026-12-07); this sketch is how to
build it, and where it differs from that design (decisions 1–5).

**Status (2026-12-07):** not started. **Next:** step 2 (the trapezoid) on branch
`go-to-position` from `master`, after TODO 74 has merged `wave-probe`. Checked against
`wave-probe` at `e7bd79b`; the files it changes are unchanged since, so its line numbers hold.

**B1 (`controller_fixes`) overlap:** B1 changes `controller_node.cpp` at lines 107–113 (travel
parameters), 192 and 1408 (`driver_address_`) and 1468–1470 (comments at the end of the class),
and its items 56, 45, 55 touch the soft-stop log and the drive status. None of that is code this
sketch changes; put the new members where this sketch says (not at the end of the class) and the
rebase is clean.

## What changes for the user

```bash
ros2 action send_goal /oscillators/sloshing/go_to_position rig_interfaces/action/GoToPosition \
  "{position: 0.15, max_velocity: 0.1, max_acceleration: 0.5}" --feedback
```

`Goal accepted`, feedback (measured position, remaining distance), then a result with `status`
0 and `final_position` within the tolerance. A refused goal is also `Goal accepted`, then at
once a result with `status: 2` (REJECTED) and the reason in `message` (decision 4).

## Decisions

1. **A native move is one `write_setpoint()`; the actuator gets two methods, not three.** The
   TODO plans `supports_native_move()`, `move_absolute()` and `native_move_done()`. But
   `LinMotActuator::write_setpoint()` already is a VAI go-to-position with position, velocity
   and acceleration (`linmot_actuator.cpp:137–144`, `LinMotDrive::move_to()`), and the bridge
   streams it every period until the next one. `move_absolute()` would be the same call. So:
   `supports_native_move()` and `native_move_done()`; the controller writes the goal's target
   once with the goal's limits.
2. **The design's "check first" (one command is one move) is answered by the firmware.** The
   bridge counts the motion command count up on *every* send
   (`firmware/linmot_serial_bridge/linmot_serial_bridge.ino:229–242`), so the drive gets a new
   VAI command every 20 ms whether the target changed or not. A VAI command while moving plans
   from where the profile generator is, so the same target with the same limits continues the
   same trajectory: waves already rely on this (a new target every 20 ms while moving). No
   bench check needed before coding; the rig check (step 6) listens and times one move.
3. **`LinMotActuator::halt()` brakes to where the slide is.** Today it only stops the stream
   (`drive_->halt()` → `clear_target()`), and the drive *finishes its last target*
   (`linmot_drive.h:93`). In a wave that target is 20 ms ahead, so it's a stop. In a native move
   it's the goal's target: Ctrl-C, the soft stop or a fault would let a 150 mm move run to the
   end. The firmware has no stop command (`CMD_*`, `.ino:70–78`). So `halt()` sends a
   go-to-position to the measured position, with the last move's velocity and acceleration
   limits, and keeps it streaming: the drive brakes at that acceleration, overshoots by
   v²/2a (0.1 m/s at 0.5 m/s²: 10 mm, never past the goal's own target, since the goal's
   profile brakes at the same rate) and comes back. Falls back to `drive_->halt()` when the
   drive refuses the move (faulted, not enabled). **For waves this changes the stop too:** the
   slide holds where the feedback was, about one period (20 ms of travel) behind the last
   target, instead of at the last target. Keep that in the rig check (step 6).
4. **Every goal is accepted, and a refusal is a result.** An action goal refused in the goal
   callback reaches the client as "Goal was rejected" with no reason; the design wants the reason
   in `message` and has REJECTED for it. So the goal callback returns `ACCEPT_AND_EXECUTE`, and
   the accepted callback checks the goal and, if it can't start, aborts it at once with
   REJECTED and the reason. It must be executing first: rcl_action allows abort only from
   EXECUTING (checked 2026-12-03 with rclpy: aborting an ACCEPTED goal fails with *invalid
   transition from state ACCEPTED with event ABORT*). `ACCEPT_AND_EXECUTE` puts it there.
5. **One more status: `INACTIVE=6`**, for a goal ended by a lifecycle transition (deactivate,
   Ctrl-C on the controller). The design's list has no code for it; `ReturnToUpright` uses
   `CONTROLLER_INACTIVE`.
6. **A worker of its own; `return_to_upright` unchanged.** `go_to_position()` follows
   `move_to_upright()` (lines 1164–1234): a loop at the control rate on the execution thread,
   checking cancel, soft stop and fault each cycle. Whether `return_to_upright` becomes a
   go-to-position later is the design's open question. Busy: a new flag `positioning_`, claimed
   under `goal_mutex_` like `returning_to_upright_`, and checked by `move_<rig>` and
   `return_to_upright` too.
7. **Limits.** Native: the goal's `max_velocity` and `max_acceleration` go to the drive as they
   are (they are the profile). Streamed: the trapezoid uses them, and the drive gets
   `velocity_cap()` / `acceleration_cap()` of them, as waves do (the positioning margins).
8. **The profile lives in `wave_math`.** It is a pure function like `quintic_blend()`, and
   `wave_math.cpp` is already built into `controller_node`, `test_wave_trajectory` and
   `test_controller_node` (`CMakeLists.txt:24, 136, 145`): no CMake change.
9. **Done and timeout.** Native: the drive reports the move finished *and* the measured position
   is within the tolerance. The position check matters in the first cycles: until the drive has
   the new command, its status still shows the previous move's "in target". Streamed: the
   profile has ended and the position is within the tolerance. Timeout for both: the profile's
   duration (the drive's VAI runs the same trapezoid) plus `return_to_upright_timeout_margin_s`.

## Changes

### 1. Interface (step 1)

New file `rig_interfaces/action/GoToPosition.action`:

```
# Goal: move to an absolute position in the rig's frame, as upright_position_m and the travel.
float64 position          # m
float64 max_velocity      # m/s, > 0, at most the drive's maximum
float64 max_acceleration  # m/s^2, > 0, at most max_goal_acceleration_mps2 (when set) and the drive's
float64 tolerance         # m; 0 = return_to_upright_default_tolerance_m
---
uint8 SUCCESS=0
uint8 CANCELED=1
uint8 REJECTED=2          # not started; message says why
uint8 FAULT=3
uint8 STOPPED=4           # soft stop
uint8 TIMEOUT=5
uint8 INACTIVE=6          # the controller left the active state
uint8 status
float64 final_position    # m, measured
string message
---
float64 position          # m, measured
float64 remaining         # m, target less position
```

`rig_interfaces/CMakeLists.txt`, after line 17 (`"action/MoveRig.action"`):

```cmake
  "action/GoToPosition.action"
```

### 2. Trapezoidal profile (step 2, ~60 lines)

`rig_controller/src/wave_math.hpp`, after line 42 (the end of `interpolate_gain()`'s
declaration), before `}  // namespace rig_controller` on line 44:

```cpp
// A move from start to target at up to max_velocity and max_acceleration (both > 0):
// accelerate, cruise, brake; a triangle when the distance is too short to reach max_velocity.
struct Trapezoid
{
  double start;           // m
  double target;          // m
  double peak_velocity;   // m/s, >= 0; below max_velocity for a triangle
  double acceleration;    // m/s^2
  double ramp_s;          // time to accelerate, and to brake
  double cruise_s;        // time at peak_velocity; 0 for a triangle
  double duration;        // s; 0 when start == target
};

Trapezoid plan_trapezoid(
  double start, double target, double max_velocity, double max_acceleration);

struct ProfileSample
{
  double position;  // m
  double velocity;  // m/s, signed
};

// At and after the profile's duration: exactly target, at rest.
ProfileSample sample_trapezoid(const Trapezoid & profile, double elapsed);
```

`rig_controller/src/wave_math.cpp`, after `interpolate_gain()` (ends line 72), before
`}  // namespace rig_controller` on line 74. `<algorithm>` and `<cmath>` are already included:

```cpp
Trapezoid plan_trapezoid(
  double start, double target, double max_velocity, double max_acceleration)
{
  const double distance = std::abs(target - start);
  // Accelerating to max_velocity and braking from it covers max_velocity^2 / max_acceleration.
  double peak = max_velocity;
  double cruise_s = (distance - max_velocity * max_velocity / max_acceleration) / max_velocity;
  if (cruise_s < 0.0) {  // too short: a triangle
    peak = std::sqrt(distance * max_acceleration);
    cruise_s = 0.0;
  }
  const double ramp_s = peak / max_acceleration;
  return {start, target, peak, max_acceleration, ramp_s, cruise_s, 2.0 * ramp_s + cruise_s};
}

ProfileSample sample_trapezoid(const Trapezoid & profile, double elapsed)
{
  if (elapsed >= profile.duration) {
    return {profile.target, 0.0};
  }
  const double t = std::max(elapsed, 0.0);
  const double a = profile.acceleration;
  double s;  // distance covered
  double v;  // speed
  if (t < profile.ramp_s) {
    s = 0.5 * a * t * t;
    v = a * t;
  } else if (t < profile.ramp_s + profile.cruise_s) {
    s = 0.5 * a * profile.ramp_s * profile.ramp_s + profile.peak_velocity * (t - profile.ramp_s);
    v = profile.peak_velocity;
  } else {
    const double left = profile.duration - t;
    s = std::abs(profile.target - profile.start) - 0.5 * a * left * left;
    v = a * left;
  }
  const double sign = profile.target >= profile.start ? 1.0 : -1.0;
  return {profile.start + sign * s, sign * v};
}
```

Zero distance needs no special case: `cruise_s` comes out negative, so it is a triangle with
`peak` 0 and `duration` 0, and every sample is the target.

### 3. Actuator (step 3)

`rig_controller/src/actuator.hpp`, after line 44 (`virtual int update_period_ms() const = 0;`),
before `};` on line 45. Defaults, so `IndraDriveActuator` and the tests' `FakeActuator` compile
unchanged:

```cpp
  // True if one write_setpoint() with the goal's position, maximum velocity and acceleration
  // makes the drive run the whole move with its own profile (go_to_position). The others get a
  // trapezoid streamed at update_period_ms().
  virtual bool supports_native_move() const {return false;}
  // After such a write: true once the drive reports the move finished (in target, not moving).
  virtual bool native_move_done() const {return false;}
```

`rig_controller/src/linmot_actuator.hpp`, after line 32 (`int update_period_ms() const
override;`):

```cpp
  bool supports_native_move() const override {return true;}
  bool native_move_done() const override;
```

and after line 39 (`double max_acceleration_mps2_{0.0};`):

```cpp
  double min_position_m_{0.0};
  double max_position_m_{0.0};
  // The last move's limits; halt() brakes with them (decision 3).
  double last_velocity_mps_{0.0};
  double last_acceleration_mps2_{0.0};
```

`rig_controller/src/linmot_actuator.cpp`, in the constructor, after line 94
(`max_acceleration_mps2_ = drive_config.max_acceleration_mps2;`):

```cpp
  min_position_m_ = drive_config.min_position_m;
  max_position_m_ = drive_config.max_position_m;
  last_velocity_mps_ = max_velocity_mps_;
  last_acceleration_mps2_ = max_acceleration_mps2_;
```

Replace `LinMotActuator::halt()`, lines 126–129:

```cpp
void LinMotActuator::halt()
{
  // Brake to where the slide is and hold there. Only stopping the stream lets the drive finish
  // its last target: 20 ms ahead in a wave, but the whole move in a go_to_position goal.
  const double here = std::clamp(drive_->position_m(), min_position_m_, max_position_m_);
  if (!drive_->move_to(here, last_velocity_mps_, last_acceleration_mps2_)) {
    drive_->halt();  // faulted or not enabled: nothing to brake
  }
}
```

In `write_setpoint()`, lines 137–144, keep the limits once the drive has taken them; the body
becomes:

```cpp
  const double velocity = std::max(std::abs(setpoint.velocity), 1e-3);
  if (!drive_->move_to(setpoint.position, velocity, setpoint.acceleration)) {
    return false;
  }
  last_velocity_mps_ = velocity;
  last_acceleration_mps2_ = setpoint.acceleration;
  return true;
```

(Its comment, lines 139–141, still says "Until step C passes setpoint.acceleration, use the
configured default"; step C is done and the acceleration is passed. Drop that sentence.)

And a new function, after `LinMotActuator::status()` (line 180–183):

```cpp
bool LinMotActuator::native_move_done() const
{
  const std::uint16_t status = drive_->status_word();
  return (status & linmot::linmot_sw::kInTargetPosition) &&
         !(status & linmot::linmot_sw::kMotionActive);
}
```

`#include <cstdint>` after line 4 (`#include <cmath>`).

`halt()` is called from the controller's worker and executor threads while the bridge thread
writes feedback; `position_m()` and `move_to()` are already used that way (`write_setpoint()`
from the worker, `halt()` from cancel), so no new locking.

### 4. Controller (step 4, ~150 lines)

All in `rig_controller/src/controller_node.cpp`.

**Includes and names.** After line 24 (`#include "rig_interfaces/action/move_rig.hpp"`):

```cpp
#include "rig_interfaces/action/go_to_position.hpp"
```

After line 36 (`using MoveRigGoalHandle = ...`):

```cpp
using GoToPosition = rig_interfaces::action::GoToPosition;
using GoToPositionGoalHandle = rclcpp_action::ServerGoalHandle<GoToPosition>;
```

After line 45 (`using rig_controller::quintic_blend;`):

```cpp
using rig_controller::plan_trapezoid;
using rig_controller::ProfileSample;
using rig_controller::sample_trapezoid;
using rig_controller::Trapezoid;
```

**The server.** In `on_configure()`, after the `move_<rig>` server (lines 381–388, ending
`action_callback_group_);`):

```cpp
    go_to_position_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    go_to_position_server_ = rclcpp_action::create_server<GoToPosition>(
      shared_from_this(),
      "go_to_position",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const GoToPosition::Goal>) {
        // Checked in go_to_position_accepted(): a rejected goal carries no reason, a result does.
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<GoToPositionGoalHandle>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      std::bind(&ControllerNode::go_to_position_accepted, this, std::placeholders::_1),
      rcl_action_server_get_default_options(),
      go_to_position_callback_group_);
```

In `release_resources()`, after line 788 (`action_callback_group_.reset();`):

```cpp
    go_to_position_server_.reset();
    go_to_position_callback_group_.reset();
```

**Busy.** The two existing busy checks also count a running go-to-position:

- `return_to_upright`, line 491:
  `} else if (goal_pending_ || returning_to_upright_ || goal_handle_ || positioning_) {`
- `goal_callback()`, line 1077:
  `if (goal_pending_ || returning_to_upright_ || positioning_ ||`
  `(goal_handle_ && goal_handle_->is_active())) {`
  and its warning, line 1080, says "another goal, a return to upright or a go to position is
  running".

**Members.** After line 1425 (`bool returning_to_upright_{false};  // guarded by goal_mutex_`):

```cpp
  bool positioning_{false};  // a go_to_position goal runs; guarded by goal_mutex_
```

After line 1449 (`rclcpp::Service<ReturnToUpright>::SharedPtr return_to_upright_service_;`):

```cpp
  rclcpp_action::Server<GoToPosition>::SharedPtr go_to_position_server_;
  rclcpp::CallbackGroup::SharedPtr go_to_position_callback_group_;
```

**The four new functions**, after `move_to_upright()` (ends line 1234), before
`execute_goal()`.

Why a goal can't start, or empty if it can. Called under `goal_mutex_`, as the checks in
`return_to_upright` are (lines 480–505):

```cpp
  std::string go_to_position_rejection(const GoToPosition::Goal & goal, double tolerance) const
  {
    if (!accepting_goals_) {
      return "Controller not active or not accepting goals";
    }
    if (soft_stop_active()) {
      return "Controller soft stopped";
    }
    if (goal_pending_ || returning_to_upright_ || goal_handle_ || positioning_) {
      return "Controller is busy";
    }
    if (actuator_->faulted()) {
      return actuator_->fault_reason();
    }
    if (!actuator_->is_live()) {
      return "Actuator not ready";
    }
    if (!std::isfinite(goal.position) || goal.position < goal_position_minimum_ ||
      goal.position > goal_position_maximum_)
    {
      return "position " + std::to_string(goal.position) + " m is outside the travel [" +
             std::to_string(goal_position_minimum_) + ", " +
             std::to_string(goal_position_maximum_) + "] m";
    }
    if (!std::isfinite(goal.max_velocity) || goal.max_velocity <= 0.0 ||
      goal.max_velocity > actuator_->max_velocity_mps())
    {
      return "max_velocity must be > 0 and at most the drive's " +
             std::to_string(actuator_->max_velocity_mps()) + " m/s";
    }
    if (!std::isfinite(goal.max_acceleration) || goal.max_acceleration <= 0.0 ||
      goal.max_acceleration > actuator_->max_acceleration_mps2() ||
      (max_goal_acceleration_mps2_ > 0.0 && goal.max_acceleration > max_goal_acceleration_mps2_))
    {
      return "max_acceleration must be > 0 and within max_goal_acceleration_mps2 and the drive's";
    }
    if (!std::isfinite(tolerance) || tolerance < 0.0) {
      return "invalid tolerance";
    }
    // As move_to_upright(): a slide resting just outside the travel may still move back in.
    const double start = actuator_->actual_position_m();
    if (!std::isfinite(start) || start < goal_position_minimum_ - return_default_tolerance_m_ ||
      start > goal_position_maximum_ + return_default_tolerance_m_)
    {
      return "current position " + std::to_string(start) + " m is invalid";
    }
    return "";
  }
```

The accepted callback (decision 4). **Pitfall:** claim `positioning_` only when the goal is
accepted; `positioning_ = rejection.empty()` would clear a running goal's claim when a second
goal is refused as busy:

```cpp
  void go_to_position_accepted(const std::shared_ptr<GoToPositionGoalHandle> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const double tolerance =
      goal->tolerance == 0.0 ? return_default_tolerance_m_ : goal->tolerance;
    std::string rejection;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      rejection = go_to_position_rejection(*goal, tolerance);
      if (rejection.empty()) {
        positioning_ = true;  // claim the controller before anyone else can
      }
    }
    if (!rejection.empty()) {
      RCLCPP_WARN(get_logger(), "go_to_position rejected: %s", rejection.c_str());
      finish_go_to_position(goal_handle, GoToPosition::Result::REJECTED, rejection);
      return;
    }
    const bool started = start_execution([this, goal_handle, goal, tolerance]() {
          uint8_t status = GoToPosition::Result::FAULT;
          std::string message;
          try {
            status = go_to_position(goal_handle, *goal, tolerance, message);
          } catch (const std::exception & error) {
            message = std::string("go_to_position failed: ") + error.what();
            RCLCPP_ERROR(get_logger(), "%s", message.c_str());
            try {
              actuator_->halt();
            } catch (...) {
              // best effort: the drive may already be unreachable
            }
          }
          {
            std::lock_guard<std::mutex> lock(goal_mutex_);
            positioning_ = false;
          }
          finish_go_to_position(goal_handle, status, message);
      });
    if (!started) {
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        positioning_ = false;
      }
      finish_go_to_position(
        goal_handle, GoToPosition::Result::INACTIVE, "Controller not active or not accepting goals");
    }
  }
```

The result. The goal is executing (`ACCEPT_AND_EXECUTE`), so abort is allowed; `canceled()` only
follows `is_canceling()`, which is the only way to CANCELED:

```cpp
  void finish_go_to_position(
    const std::shared_ptr<GoToPositionGoalHandle> & goal_handle, uint8_t status,
    const std::string & message)
  {
    auto result = std::make_shared<GoToPosition::Result>();
    result->status = status;
    result->message = message;
    result->final_position = std::numeric_limits<double>::quiet_NaN();
    try {
      result->final_position = actuator_->actual_position_m();
    } catch (...) {
      // leave NaN: the drive may be unreachable
    }
    try {
      if (status == GoToPosition::Result::SUCCESS) {
        goal_handle->succeed(result);
      } else if (status == GoToPosition::Result::CANCELED) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "Could not send go_to_position result: %s", error.what());
    }
  }
```

The move. Native: one write with the goal's limits (decision 7), then only watch. Streamed: the
trapezoid through `publish_and_write_setpoint()`, as `move_to_upright()` streams its blend:

```cpp
  uint8_t go_to_position(
    const std::shared_ptr<GoToPositionGoalHandle> & goal_handle,
    const GoToPosition::Goal & goal, double tolerance, std::string & message)
  {
    const double start = actuator_->actual_position_m();
    const Trapezoid profile =
      plan_trapezoid(start, goal.position, goal.max_velocity, goal.max_acceleration);
    const double deadline = profile.duration + return_timeout_margin_s_;
    const bool native = actuator_->supports_native_move();
    const double velocity_cap_mps = velocity_cap(goal.max_velocity);
    const double acceleration_cap_mps2 = acceleration_cap(goal.max_acceleration);
    RCLCPP_INFO(
      get_logger(), "Go to position: %.1f -> %.1f mm in %.1f s (%s)", start * 1e3,
      goal.position * 1e3, profile.duration, native ? "the drive's profile" : "streamed");

    if (native &&
      !publish_and_write_setpoint(goal.position, 0.0, goal.max_velocity, goal.max_acceleration))
    {
      actuator_->halt();
      message = "Actuator rejected the move: " + actuator_->fault_reason();
      return GoToPosition::Result::FAULT;
    }
    auto feedback = std::make_shared<GoToPosition::Feedback>();
    const auto t0 = std::chrono::steady_clock::now();
    rclcpp::WallRate loop_rate(control_rate_hz_);  // steady clock, like t0

    while (rclcpp::ok() && !stop_execution_.load()) {
      if (goal_handle->is_canceling()) {
        actuator_->halt();
        message = "Canceled; actuator halted and remains enabled";
        return GoToPosition::Result::CANCELED;
      }
      if (soft_stop_active()) {
        actuator_->halt();
        message = "Soft stop engaged; actuator halted and remains enabled";
        return GoToPosition::Result::STOPPED;
      }
      if (actuator_->faulted()) {
        actuator_->halt();
        message = actuator_->fault_reason();
        return GoToPosition::Result::FAULT;
      }
      const double t =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      if (!native) {
        const ProfileSample sample = sample_trapezoid(profile, t);
        if (!publish_and_write_setpoint(
            sample.position, sample.velocity, velocity_cap_mps, acceleration_cap_mps2))
        {
          actuator_->halt();
          message = "Actuator rejected a setpoint: " + actuator_->fault_reason();
          return GoToPosition::Result::FAULT;
        }
      }
      const double position = actuator_->actual_position_m();
      feedback->position = position;
      feedback->remaining = goal.position - position;
      goal_handle->publish_feedback(feedback);

      // Native: the position check also covers the first cycles, while the drive's status
      // still shows the previous move's "in target" (decision 9).
      const bool ended = native ? actuator_->native_move_done() : t >= profile.duration;
      if (ended && std::abs(goal.position - position) <= tolerance) {
        actuator_->halt();
        message = "At position";
        return GoToPosition::Result::SUCCESS;
      }
      if (t >= deadline) {
        actuator_->halt();
        message = "Timed out before reaching the position";
        return GoToPosition::Result::TIMEOUT;
      }
      loop_rate.sleep();
    }
    actuator_->halt();
    // A driver fault deactivates the node, which also ends this loop.
    if (actuator_->faulted()) {
      message = actuator_->fault_reason();
      return GoToPosition::Result::FAULT;
    }
    message = "Interrupted by lifecycle transition";
    return GoToPosition::Result::INACTIVE;
  }
```

How it ends on a lifecycle transition or a driver fault: `stop_activity()` (line 767) calls
`stop_execution()`, which sets `stop_execution_` and joins the worker; the loop ends, the worker
clears `positioning_` and sends INACTIVE or FAULT. `abort_active_goal()` only knows `move_<rig>`
goals and needs no change.

`halt()` at SUCCESS on a native move: with decision 3 it re-targets the measured position, which
is within the drive's in-target window of the target; kept for the same ending on every path.

## Tests (Claude's)

**Step 2, `rig_controller/test/test_wave_trajectory.cpp`** (already builds `wave_math.cpp`):

1. Trapezoid 0 → 0.15 m at 0.1 m/s, 0.5 m/s²: ramp 0.2 s, cruise 1.3 s, duration 1.7 s, peak
   0.1 m/s.
2. Triangle 0 → 0.004 m at 0.1 m/s, 0.5 m/s²: peak √(0.004 × 0.5) ≈ 0.045 m/s, no cruise.
3. Sampled finely: no step in position, velocity within ±max_velocity, its differences within
   max_acceleration (plus rounding); the position is monotonic.
4. Ends exactly at the target (==) at and after the duration, at rest; starts at the start.
5. Backwards (0.15 → 0.05): mirrored, negative velocity.
6. Zero distance: duration 0, every sample the target.

**Step 3, `rig_controller/test/test_linmot_actuator.cpp`** against `BridgeSim`
(`drivers/linmot_serial_driver/tests/bridge_sim.h`). The simulator jumps to each target and
never sets `kInTargetPosition`; it gets the bit set when not homing and at its target, and keeps
the last go-to-position frame's velocity and acceleration:

7. `supports_native_move()` is true; `native_move_done()` false before the first move, true once
   the simulated drive reports in target.
8. `halt()` after a write streams a go-to-position to the current position with that write's
   velocity and acceleration.
9. `halt()` on a faulted drive sends no go-to-position (falls back to stopping the stream).

**Step 4, `rig_controller/test/test_controller_node.cpp`.** `FakeActuator` gains
`bool native{false}` and `std::atomic<bool> native_done{true}` behind the two overrides. With an
action client for `go_to_position`:

10. Streamed (`follow_setpoints`): succeeds; the written positions follow the trapezoid (first
    near the start, last exactly the target, steps within max_velocity × period); feedback seen;
    the speed cap is `velocity_cap()` of max_velocity.
11. Native: exactly one write, with the goal's position, max_velocity and max_acceleration;
    succeeds once `native_done` and the position is within the tolerance; not before, while
    `native_done` is true but the position is still at the start (decision 9).
12. Cancel mid-move: CANCELED, halt called; the next goal is accepted.
13. Soft stop mid-move: STOPPED, halt called. A fault mid-move: FAULT.
14. Timeout: the fake doesn't move; TIMEOUT after the duration plus the margin.
15. Deactivate mid-move: INACTIVE.
16. Every rejection, each with REJECTED and its message: outside the travel (linear and an
    angular drive's degree limits), max_velocity ≤ 0 and above the drive's, max_acceleration ≤ 0,
    above `max_goal_acceleration_mps2` and above the drive's, negative tolerance, start position
    invalid, soft stop engaged, actuator faulted, node inactive.
17. Busy, both ways: `go_to_position` refused (REJECTED, "busy") while a `move_<rig>` goal, a
    return to upright, or another `go_to_position` runs, and the running one still finishes
    (the `positioning_` pitfall); `move_<rig>` and `return_to_upright` refused while a
    `go_to_position` runs.
18. Tolerance 0 uses `return_to_upright_default_tolerance_m`.

## Docs (Claude's, step 5)

- `README.md`: a short CLI section (the command above, the statuses, Ctrl-C).
- *The design* below: point *Native moves in the actuator* and its "To check first" to
  this sketch's decisions 1–3, and add INACTIVE to the interface.

## Check on the rig (step 6)

On the sloshing oscillator:

1. Moves of a few sizes and speeds: 10 mm and 150 mm at 0.05 and 0.2 m/s, 0.5 m/s². Quiet
   (decision 2); each takes about the planned duration (printed in the controller's log).
2. Ctrl-C mid-move on the 150 mm move at 0.2 m/s: the slide brakes within a few mm, comes back
   to where it stopped and holds (decision 3).
3. The soft stop mid-move: the same, status STOPPED.
4. A rejection: `position: 0.19` (outside 0.015–0.185): REJECTED with the travel in `message`.
5. **A wave cancelled mid-run** (`move_oscillator`, Ctrl-C at full stroke), because decision 3
   changes `halt()` for waves too: the slide stops near where it was, no jolt.

Then one streamed move on the ladertanken wavemaker (IndraDrive): 50 mm at 0.05 m/s.

## Found while checking

`handle_accepted_callback()` (`move_<rig>`) defers its goals (`ACCEPT_AND_DEFER`, line 1090) and,
when the node stops accepting goals between the goal callback and this callback, calls
`abort_goal()` on a goal that is still ACCEPTED (lines 1118 and 1140). rcl_action refuses that
(decision 4), `abort_goal()` logs "Could not abort goal", and the client is left waiting. Rare (a
deactivate at that instant), and outside this branch. Fix: `goal_handle->execute();` before each
of those two `abort_goal()` calls. A candidate for a TODO item, or for B1 since it edits this
file.

## The design (from TODO.md, 2026-10-27)

An action that moves a rig to a position with a given maximum velocity and acceleration, for
CLI users. First wanted for the LinMot sloshing oscillator and a future carriage; available on
every rig (for the wavemakers it is not needed, but costs nothing).

### Decisions (2026-10-27)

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

### Behaviour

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

### Interface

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

### Native moves in the actuator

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

### Streamed profile

A trapezoid: accelerate at `max_acceleration` to `max_velocity`, cruise, brake at
`max_acceleration`; a triangle when the distance is too short to reach `max_velocity`. A pure
function next to `wave_math` (`rig_controller/src/`), sampled at the control rate and written
through `publish_and_write_setpoint()` like waves and returns, with the velocity and
acceleration caps from the goal.

### Steps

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

### Open

- Whether `return_to_upright` should become a go-to-position to the upright with default
  limits (the service stays for compatibility). Decide after step 4.
