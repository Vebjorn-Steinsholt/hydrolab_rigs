# Sketch: split `controller_node.cpp` (TODO 61)

What to code so the controller's parameter checks and its soft stop can be read, reviewed and
tested on their own, with no change in behaviour, and why. Replaces the short plan in
[remaining_items_sketch.md](remaining_items_sketch.md), *61*. Line numbers are those of
`rig_controller/src/controller_node.cpp` at `73e1744` (1496 lines).

**Status (2026-12-12):** sketched. 75 is done, so the hook builds and runs the gtests on every
push of this work. **Next:** step 1 (`controller_config`), pushed and green on its own, then step
2, then step 3.

## Problem

`controller_node.cpp` is 1496 lines. `on_configure()` alone is lines 159–653 (495 lines):

| Lines | What |
|---|---|
| 161–357 | Read and check the parameters: 23 early `return CallbackReturn::FAILURE`, each after an `RCLCPP_ERROR` |
| 358–379 | Build the actuator; check the return speed against it |
| 380–398 | Action server, callback groups, cancel client |
| 400–453 | The `cancel_all_goals` service, its callback inline |
| 455–592 | The `return_to_upright` service, its callback inline (138 lines) |
| 594–602 | Publishers |
| 603–637 | The soft stop subscription and its state |
| 638–650 | The fault timer; the *Configuring* log |

The soft stop, the safety-relevant part, is spread over the file:

- its state is set up in `on_configure()` (358–359, 603–637)
- `check_soft_stop_liveness()` is at 729–751
- `soft_stop_active()` is at 765–769
- it is released in `release_resources()` (801, 806)
- eight members: 1453, 1457, 1462–1466, 1472

The parameter checks can only be tested through a lifecycle transition with a fake drive.

## What changes for the user

Nothing: the same parameters, logs, lifecycle and goals. The journal lines (`Soft stop connected`,
`No Soft stop message received for over ...`, the configure errors) keep their text and their
logger name, so the rig tests' `grep`s still work.

## Decisions

1. **Three steps, one commit each, gtests green after each.** First the config (no threads
   involved), then the soft stop, then the service callbacks. A failure then points to one step.
2. **The config checks throw.** `ControllerConfig::from_parameters(node)` follows
   `DriveScale::from_parameters()` (`drive_scale.hpp:29`): it throws `std::invalid_argument`
   with today's message, and `on_configure()` logs `error.what()` and returns `FAILURE`. That
   gives the same log line and the same result. `DriveScale`'s own throw (line 211) passes
   through unchanged.
3. **One `config_` member instead of 23.** Keep today's names without the trailing underscore
   (`water_depth_` → `config_.water_depth`), so the rename can be done with `sed` and the compiler
   finds every use. Renaming the fields (`wavemaker_position_offset` → `upright_m`) is a separate
   later change.
   - Recommended over the alternative: keeping the members and copying the struct into them in
     `on_configure()`. That is a smaller diff but leaves two copies of every value.
4. **The parameter declarations move with the checks** (lines 86–128, into
   `declare_controller_parameters(node)`). Without them a test can't call `from_parameters()` on a
   plain `LifecycleNode`. The actuators keep declaring their own parameters.
5. **The soft stop monitor is a plain member with `start()` and `reset()`, not a
   `unique_ptr`.** `release_resources()` runs on the lifecycle thread. A goal or return thread can
   still call `soft_stop_active()` at that moment (`goal_callback` at 1078, `move_to_upright()`
   at 1205, `execute_goal()` at 1270). Today the atomics are members of the node and outlive every
   transition. A `unique_ptr` reset in `release_resources()` would free them under that thread.
   So `reset()` drops only the subscription and its callback group, exactly what lines 801 and
   806 do today, and the atomics stay alive.
6. **The 5 s "not published" window still starts before the actuator is built.** Today
   `soft_stop_configured_ns_` is set at line 358, before `actuator_factory_()`. The subscription
   is created at line 614, after it. Connecting to the drive can take seconds. So `start()` takes
   the time from line 358 as an argument, rather than reading the clock itself.
7. **The tests in `test_controller_node.cpp` stay where they are, unchanged.** That is 61's
   *Done when*. They test the wiring through a lifecycle transition:
   - `ConfigureFailsForInvalidTransferGain` (1631)
   - `ConfigureFailsForInvalidGainTable` (1661)
   - `ConfigureRejectsHingeOutsideWater` (1878)
   - `OldParameterNamesFailConfigure` (1983)
   - `VerticalOscillatorConfigureFailsForInvalidDirection` (2320)

   The new `test_controller_config.cpp` adds one case per check, without a lifecycle. This
   replaces the earlier plan's "moved from `test_controller_node.cpp`", which would have changed
   the tests that are supposed to prove nothing changed.
8. **Goal execution stays in the node**, as in the earlier plan. It shares `goal_mutex_`, the
   worker thread and the fault state.
9. **The service callbacks become member functions in the same file** (step 3). The two inline
   lambdas, lines 402–451 and 457–590, become `on_cancel_all_goals()` and
   `on_return_to_upright()`. Their bodies move as they are: they only capture `this`. That
   shrinks `on_configure()` to about 80 lines.

## Changes

### Step 1: `controller_config`

**1a. `rig_controller/src/controller_config.hpp` (new).**

```cpp
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "drive_scale.hpp"

namespace rig_controller
{

// Declares every parameter the controller reads (the actuators declare their own).
void declare_controller_parameters(rclcpp_lifecycle::LifecycleNode & node);

// Everything on_configure() reads from the parameters, checked. from_parameters() throws
// std::invalid_argument with the message on_configure() logs.
struct ControllerConfig
{
  std::string rig{"wavemaker"};
  std::string wavemaker_type;
  double wavemaker_position_offset{0.0};
  bool upright_is_minimum{false};
  double water_depth{0.0};
  double wavemaker_transfer_gain{1.0};
  std::vector<double> gain_periods;
  std::vector<double> gain_values;
  double flap_attachment_height{0.0};
  double hinge_height{0.0};
  DriveScale drive_scale;
  double travel_minimum{0.0};
  double travel_maximum{0.0};
  double goal_position_minimum{0.0};
  double goal_position_maximum{0.0};
  double return_max_velocity_mps{0.1};
  double return_min_duration_s{1.0};
  double return_default_tolerance_m{0.002};
  double return_timeout_margin_s{2.0};
  double positioning_velocity_margin{1.2};
  double positioning_acceleration_margin{1.2};
  double max_goal_acceleration_mps2{0.0};
  double min_period_s{0.0};
  int64_t soft_stop_timeout_ns{0};

  static ControllerConfig from_parameters(rclcpp_lifecycle::LifecycleNode & node);
};

}  // namespace rig_controller
```

The node needs to be non-`const`: the renamed-parameter check (line 179) calls
`get_node_parameters_interface()`, and that method is non-`const`.

**1b. `rig_controller/src/controller_config.cpp` (new).**
- `declare_controller_parameters()`: lines 86–128 as they are, with `declare_parameter` becoming
  `node.declare_parameter`, and their comments kept.
- `from_parameters()`: lines 161–357 in the same order. Each
  `RCLCPP_ERROR(get_logger(), X); return CallbackReturn::FAILURE;` becomes
  `throw std::invalid_argument(X);`, and `get_parameter` becomes `node.get_parameter`. Messages
  built with `%s` become string concatenation. For example, the renamed check at 184–190:

```cpp
    if (new_name.empty()) {
      throw std::invalid_argument("Parameter " + old_name + " was removed; delete it");
    }
    throw std::invalid_argument("Parameter " + old_name + " was renamed to " + new_name);
```

and the `DriveScale` block at 210–215 shrinks to one line, because its exception already has the
right type:

```cpp
  config.drive_scale = DriveScale::from_parameters(node);
```

- `soft_stop_timeout_ns` is lines 603–605, moved here as they are, with no new check (see
  *Found on the way*).

**1c. `controller_node.cpp`.**
- After line 33 (`#include "drive_scale.hpp"`): `#include "controller_config.hpp"`.
- Constructor, lines 85–128 → one line, which keeps the order of declaration:

```cpp
    rig_controller::declare_controller_parameters(*this);
```

- `on_configure()`, lines 161–357 → the lines below. Then line 358 onwards stays (step 2 changes
  358–359):

```cpp
    try {
      config_ = rig_controller::ControllerConfig::from_parameters(*this);
    } catch (const std::invalid_argument & error) {
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      return CallbackReturn::FAILURE;
    }
```

- Members, in lines 1415–1446: delete the 23 config members (`rig_`, `wavemaker_type_`,
  `travel_minimum_`, `travel_maximum_`, `goal_position_minimum_`, `goal_position_maximum_`,
  `upright_is_minimum_`, `wavemaker_position_offset_`, `flap_attachment_height_`,
  `hinge_height_`, `water_depth_`, `drive_scale_`, `return_max_velocity_mps_`,
  `positioning_velocity_margin_`, `positioning_acceleration_margin_`,
  `max_goal_acceleration_mps2_`, `min_period_s_`, `return_min_duration_s_`,
  `return_default_tolerance_m_`, `return_timeout_margin_s_`, `wavemaker_transfer_gain_`,
  `gain_periods_`, `gain_values_`), and `soft_stop_timeout_ns_` (1464). Add one:

```cpp
  rig_controller::ControllerConfig config_;
```

- The uses left in the node (about 60: 165 today, 85 of them in lines 161–357, which moved) with
  `sed`, one pattern per member, for example `sed -i 's/\bwater_depth_\b/config_.water_depth/g'
  src/controller_node.cpp`. Then build: any use the patterns missed is a compile error, not a silent
  change.

**1d. `rig_controller/CMakeLists.txt`.** Add `src/controller_config.cpp` to
`add_executable(controller_node` (line 20) and to `ament_add_gtest(test_controller_node`
(line 146). Add a new target `test_controller_config` with `test/test_controller_config.cpp`,
`src/controller_config.cpp` and the same dependencies as `test_controller_node`, minus the
drivers.

**Pitfall.** A failed configure now leaves `config_` as it was. Today a failure partway through
left the members half-assigned (e.g. `rig_` already changed). Nothing reads them until the next
successful configure, so nothing changes in practice.

### Step 2: `soft_stop_monitor`

**2a. `rig_controller/src/soft_stop_monitor.hpp` (new).**

```cpp
#pragma once

#include <atomic>
#include <cstdint>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/bool.hpp"

namespace rig_controller
{

// The soft stop as the controller sees it (TODO 36, 56): stopped until a message says
// released, and stopped again when messages stop for longer than the timeout. start() and
// reset() run on the lifecycle thread, active() on any thread. reset() keeps the state, so a
// goal thread still running during cleanup reads valid memory.
class SoftStopMonitor
{
public:
  // Subscribes to soft_stop. configured_ns starts the 5 s "has not published" window.
  void start(rclcpp_lifecycle::LifecycleNode & node, int64_t timeout_ns, int64_t configured_ns);
  // Drops the subscription and its callback group; for release_resources().
  void reset();
  bool active() const;
  // Every 100 ms, from the node's fault timer: the two liveness logs.
  void check();

private:
  static int64_t steady_now_ns();

  rclcpp::Logger logger_{rclcpp::get_logger("controller")};
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription_;
  int64_t timeout_ns_{0};
  int64_t configured_ns_{0};
  std::atomic<bool> stopped_{true};
  std::atomic<int64_t> last_msg_ns_{0};
  bool missing_logged_{false};
  bool silent_logged_{false};
};

}  // namespace rig_controller
```

**2b. `rig_controller/src/soft_stop_monitor.cpp` (new).**
- `start()`: first `logger_ = node.get_logger();`, so the logs keep the node's logger name. Then
  lines 359 and 603–637 in their order: set `missing_logged_ = false`, the timeout, `stopped_`
  and `last_msg_ns_`, create the callback group and the subscription (the callback body of lines
  617–633 as it is, with the members renamed), set `silent_logged_ = false`, and log
  `Waiting for soft_stop; ...`. Use `node.create_callback_group` and
  `node.create_subscription`.
- `check()`: lines 731–750, with `get_logger()` becoming `logger_`.
- `active()`: lines 767–768.
- `reset()`, in the order of `release_resources()` (callback group at 801, subscription at 806):

```cpp
void SoftStopMonitor::reset()
{
  callback_group_.reset();
  subscription_.reset();
}
```

- `steady_now_ns()`: a copy of lines 759–763. The node keeps its own copy for the other users
  (617 moves here; 734 and 744 move here too).

**2c. `controller_node.cpp`.**
- After the `controller_config.hpp` include: `#include "soft_stop_monitor.hpp"`.
- Lines 358–359 → one line. It stays before `actuator_factory_()` (decision 6):

```cpp
    const int64_t soft_stop_configured_ns = steady_now_ns();
```

- Lines 603–637 → one line, between the `actuator_setpoint_publisher_` lines (601–602) and
  `fault_timer_` (638):

```cpp
    soft_stop_.start(*this, config_.soft_stop_timeout_ns, soft_stop_configured_ns);
```

- Line 642, in the fault timer: `check_soft_stop_liveness();` → `soft_stop_.check();`.
- Lines 729–751 (`check_soft_stop_liveness()`): delete.
- Lines 765–769: keep the name, so the call sites at 485, 1078, 1205 and 1270 stay unchanged:

```cpp
  bool soft_stop_active() const
  {
    return soft_stop_.active();
  }
```

- `release_resources()`: line 801 (`soft_stop_callback_group_.reset();`) →
  `soft_stop_.reset();`; delete line 806 (`soft_stop_subscription_.reset();`).
- Members: delete 1453, 1457, 1462, 1463, 1465, 1466 and 1472 (1464 went in step 1). Add:

```cpp
  rig_controller::SoftStopMonitor soft_stop_;
```

**2d. `CMakeLists.txt`.** Add `src/soft_stop_monitor.cpp` to `controller_node` and
`test_controller_node`, as in 1d.

**Pitfall.** `test_controller_node.cpp` includes the `.cpp` (line 32). If a test reads a private
soft stop member, it now fails to compile. `grep -n "soft_stop" test/test_controller_node.cpp`
on `73e1744` shows only the releaser and the `soft_stop_timeout_s` override (231–299), so none
should fail.

### Step 3: the service callbacks as member functions

In `controller_node.cpp`, the lambda at 402–451 becomes:

```cpp
  void on_cancel_all_goals(
    std::shared_ptr<rclcpp::Service<CancelAllGoals>> service,
    std::shared_ptr<rmw_request_id_t> request_id,
    std::shared_ptr<CancelAllGoals::Request> request)
```

The lambda at 457–590 becomes `on_return_to_upright(...)` with the `ReturnToUpright` types. Put
both after `on_shutdown()` (line 724) in the `private:` section, with their bodies as they are.
The two `create_service` calls (400, 455) then pass:

```cpp
      std::bind(
        &ControllerNode::on_return_to_upright, this, std::placeholders::_1,
        std::placeholders::_2, std::placeholders::_3),
```

That is the same form as the action server's `std::bind` at line 384.

## Tests and docs

- **All gtests pass unchanged** after each step. The hook (75) runs them on every push that
  touches the `.cpp` files.
- **New `rig_controller/test/test_controller_config.cpp`** (Claude's). It uses a plain
  `rclcpp_lifecycle::LifecycleNode` with parameter overrides, then calls
  `declare_controller_parameters()` and `from_parameters()`:
  - one case per check, with `EXPECT_THROW` and the message, for all 23 checks
  - a valid piston, flap, oscillator and vertical config each pass, and the derived
    `goal_position_minimum`/`maximum` are right for an angular and a linear drive
  - the old names from the `renamed` map each throw, with "renamed to" or "removed"
- Docs: none for users. LAB_PERSONNEL.md, *Tests*: add `test_controller_config` to the list of
  gtests.

## Check on the rig

The soft stop is a safety path, and the gtests run it against a fake. After step 2, on the RPi5
with `ladertanken`, before merging:

1. Start the service: `Soft stop connected`, and no `No Soft stop message` in 5 min idle (36).
2. A wave from the page; press the soft stop mid-wave: `Soft stop engaged: stopping the motion`,
   the paddle stops; release it: a new wave starts (C9–C11).
3. `systemctl stop soft_stop@ladertanken` while idle: `No Soft stop message received for over
   500 ms`, and a goal is rejected. Start it again: `Soft stop messages resumed after ... ms`
   (56).
4. Stop the soft stop before starting the wavemaker. After 5 s: `Soft stop has not published
   within 5 s of configure`.
5. `systemctl stop wavemaker@ladertanken` during a wave: `Drive disabled` as on 2026-12-08 (29).

## Found on the way (not part of 61)

`soft_stop_timeout_s` is not checked (lines 603–605):
- **A negative value or 0** makes the soft stop always active. That is safe.
- **NaN** makes the `static_cast<int64_t>` undefined.
- **A very large value**, like the tests' `1e6`, switches off the liveness check without any
  log.

A check (finite, `> 0`, at most a few seconds) would belong in `from_parameters()`, but it
changes behaviour, so it is a separate item. Yours to decide.
