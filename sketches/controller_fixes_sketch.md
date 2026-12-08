# Sketch: controller fixes (TODO items 29, 30, 31, 32, 36)

**Status (2026-12-08):** coded, rig check left. Sections 1–4 (36, 29–32) are done with their
gtests (29: `StopGivesUpAfterDisableTimeout`, 30: `TravelLimitsDeclaredForAngularDrive`, 31:
`test_bridge_node` on `stop_wave`), and so are 56, 55 and 45 from
[remaining_items_sketch.md](remaining_items_sketch.md), on `controller_fixes` (`969955b`); 36
passed on the rig on 2026-12-03. TODO 74 is done (`master` at `d809f54`). **Next:** section 5 on
the rig, then merge into `master` and retire this sketch.

**How to read the code blocks.** Every block was copied from the files at commit `89ad9e4`
(2026-12-02). It shows a few unchanged lines before and after the change, so you can find the
place. Lines marked `// NEW` or `// CHANGED` (`# NEW` in yaml) are the ones to type; everything
else is already there. A `// REMOVE` line is to be deleted. The line numbers are for `89ad9e4`.

**Claude's part:** the tests, and the docs (section 6). Each section says what its test checks.

## Problem

- **29.** `IndraDrive::disable()` waits up to `step_timeout_ms` (10 s) for standstill and again
  for torque off: up to 20 s inside `on_deactivate`, `on_cleanup`, `on_error` or `on_shutdown`.
- **30.** The controller declares `travel_minimum_m` / `travel_maximum_m` only when `drive_motion`
  is `linear` at construction. If `drive_motion` is set to `linear` after that, `on_configure`
  throws `ParameterNotDeclaredException`.
- **31.** The bridge's `height`, `period` and `stop` subscriptions use depth 10, not
  `command_qos`. The `stop` topic and the `stop` service have the same name.
- **32.** The unused `driver_address_` member, two commented-out members, and the placeholder
  license in every `package.xml`.

## Decisions (2026-11-05)

1. **29: a separate `disable_timeout_ms` for `disable()`, default 3000.** It applies to each of
   the two waits, so the worst case is 6 s instead of 20 s. That is less than `run.sh`'s
   `sigterm_timeout:=20`. `enable()` keeps `step_timeout_ms`, because power-up and homing can take
   long. The 3 s is a guess; the rig check (section 5) measures it. If the drive doesn't reach
   standstill in time, torque off is sent anyway, as today.
2. **30: always declare both.** An angular drive ignores them: its limits come from
   `min_position_deg` / `max_position_deg`.
3. **31: `command_qos` everywhere, and rename the service to `stop_wave`.** The QoS change doesn't
   change behaviour (`10` and `QoS(10).reliable()` are the same profile). Only the terminal and
   `test_bridge_node` use the service. The web page publishes the `stop` topic.
4. **32: remove the dead code; you choose the license.** The `driver_address` parameter stays
   declared, because `IndraDriveActuator` reads it.

## 1. Soft stop subscription in its own group (item 36): done

The fix, `}, options);` in `on_configure()`, is in `bf0d19b`. The gtest
`SoftStopServedDuringBlockingActivate` is in `616cfa9`. Left: the rig check.

## 2. A shorter timeout for `disable()` (item 29): done

**`drivers/mgate5101_driver/include/mgate/indradrive.h`**, `struct IndraDriveConfig`, line 70:

```cpp
    double max_velocity_rpm = 100.0;
    double in_position_tol_deg = 0.1;  // S-0-0057 position window

    int step_timeout_ms = 10000;  // per state-machine step in enable()
    int disable_timeout_ms = 3000;  // each of the two waits in disable(): standstill, torque off
};

class IndraDrive {
```

Two changes: the `step_timeout_ms` comment loses `/disable()` (it was
`// per state-machine step in enable()/disable()`), and the `disable_timeout_ms` line is new.
They have no markers because the line would be too long.

Same file, the comment above `disable()`, line 103:

```cpp
    // Drive Halt (stays powered, holds position).
    void halt();
    // Halt, wait for standstill, remove drive ON. Stays in operating mode.
    // Each wait is bounded by disable_timeout_ms; torque off goes out even if standstill times out.   // NEW
    bool disable();
    // Control word 0: drive off and back to parameter mode (as found at start).
    void shutdown();
```

**`drivers/mgate5101_driver/src/indradrive.cpp`**, `IndraDrive::disable()`, line 275. Two
`cfg_.step_timeout_ms` become `cfg_.disable_timeout_ms`:

```cpp
bool IndraDrive::disable() {
    using namespace indra_cw;
    bool ok = true;
    if (enabled_.load() && drv_.online()) {
        set_control(kOperatingMode | kDriveOn);  // Drive Halt: decelerate and hold
        ok = wait_for("standstill", cfg_.disable_timeout_ms, standstill, false);   // CHANGED
    }
    enabled_.store(false);
    set_control(kOperatingMode);  // torque off
    if (drv_.online()) ok = wait_for("torque off", cfg_.disable_timeout_ms, without_torque, false) && ok;   // CHANGED
    return ok;
}
```

**`rig_controller/src/indradrive_actuator.cpp`**, the parameter declarations, line 55:

```cpp
  declare_parameter_if_missing(node, "hold_velocity_rpm", 10.0);
  declare_parameter_if_missing(node, "in_position_tol_deg", 0.1);
  declare_parameter_if_missing(node, "step_timeout_ms", 10000);
  declare_parameter_if_missing(node, "disable_timeout_ms", 3000);   // NEW
  declare_parameter_if_missing(node, "drive_motion", std::string("linear"));
  declare_parameter_if_missing(node, "actuator_lead_m_per_degree", 0.0);
```

Same file, where `drive_config` is filled, line 127. One new line, and one more condition in the
check:

```cpp
  drive_config.max_velocity_rpm = node.get_parameter("max_velocity_rpm").as_double();
  drive_config.in_position_tol_deg = node.get_parameter("in_position_tol_deg").as_double();
  drive_config.step_timeout_ms = node.get_parameter("step_timeout_ms").as_int();
  drive_config.disable_timeout_ms = node.get_parameter("disable_timeout_ms").as_int();   // NEW

  if (drive_config.min_position >= drive_config.max_position ||
    drive_config.max_velocity_rpm <= 0.0 || drive_config.in_position_tol_deg < 0.0 ||
    drive_config.step_timeout_ms <= 0 || drive_config.disable_timeout_ms <= 0)   // CHANGED
  {
    throw std::invalid_argument("invalid IndraDrive limits or timeout");
  }
  hold_velocity_rpm_ = node.get_parameter("hold_velocity_rpm").as_double();
```

Same file, `IndraDriveActuator::stop()`, line 224. It times `disable()` and logs how long it
took, for the rig check in section 5. `logger_` is the member that `start()` already sets (line
158), and `<chrono>` is already included.

```cpp
void IndraDriveActuator::stop()
{
  has_target_ = false;
  if (indradrive_) {
    indradrive_->disable();                                                    // REMOVE
    const auto disable_start = std::chrono::steady_clock::now();              // NEW
    const bool disabled = indradrive_->disable();                             // NEW
    const double disable_duration_s = std::chrono::duration<double>(          // NEW
      std::chrono::steady_clock::now() - disable_start).count();              // NEW
    if (disabled) {                                                           // NEW
      RCLCPP_INFO(logger_, "Drive disabled in %.2f s", disable_duration_s);   // NEW
    } else {                                                                  // NEW
      RCLCPP_WARN(                                                            // NEW
        logger_, "Drive disable did not complete in %.2f s: %s",              // NEW
        disable_duration_s, indradrive_->last_error().c_str());               // NEW
    }                                                                         // NEW
  }
  if (mgate_driver_) {
    mgate_driver_->stop();
  }
}

bool IndraDriveActuator::write_setpoint(const ActuatorSetpoint & setpoint)
```

**`wavemaker_bringup/config/wavemakers.yaml`**, the ladertanken block, line 29:

```yaml
    min_position_deg: -275.0
    max_position_deg: 275.0
    in_position_tol_deg: 0.1
    step_timeout_ms: 10000
    disable_timeout_ms: 3000         # NEW  each wait in disable(); measure on the rig (controller_fixes_sketch section 5)
    # The code's defaults, written out (2026-11-12) so every limit is visible here.
    max_goal_acceleration_mps2: 0.0   # 0 = no limit: only the drive's own acceleration limits a goal
```

**`oscillator_bringup/config/oscillator.yaml`**, the `/oscillators/vertical/controller` block
(the IndraDrive), line 58:

```yaml
    hold_velocity_rpm: 60.0          # 10 mm/s
    in_position_tol_deg: 0.1         # position tag units: 0.1 mm
    step_timeout_ms: 10000
    disable_timeout_ms: 3000         # NEW  each wait in disable()
    return_to_upright_max_velocity_mps: 0.02
```

The sloshing oscillator (LinMot, line 25) is not affected: `disable_timeout_ms` is for the
IndraDrive only.

**Test (Claude):** in `test_indradrive_actuator.cpp`, a `stuck` flag on `FakeMGate` that keeps the
status word at ready `AF` without standstill, and a test `StopGivesUpAfterDisableTimeout` after
`HaltAfterStopDoesNothing`. With `disable_timeout_ms` 200, `stop()` returns in under 1 s
(it would take 20 s with `step_timeout_ms`), and torque off is sent anyway.

## 3. Travel limits always declared (item 30): done

**`rig_controller/src/controller_node.cpp`**, constructor, line 110. Remove the `if`, keep the
two declarations:

```cpp
    declare_parameter<std::string>("drive_motion", "linear");
    declare_parameter<double>("drive_velocity_per_unit_per_s", 1.0 / 6.0);
    declare_parameter<double>("drive_m_per_unit", 1.0);
    declare_parameter<int>("drive_direction", 1);
    if (get_parameter("drive_motion").as_string() == "linear") {   // REMOVE
      declare_parameter<double>("travel_minimum_m", 0.0);          // REMOVE
      declare_parameter<double>("travel_maximum_m", 1.0);          // REMOVE
    }                                                              // REMOVE
    // Linear drives only; an angular drive takes its limits from min/max_position_deg.   // NEW
    // Declared always, so drive_motion can change before configure.                      // NEW
    declare_parameter<double>("travel_minimum_m", 0.0);                                   // NEW
    declare_parameter<double>("travel_maximum_m", 1.0);                                   // NEW
    declare_parameter<double>("actuator_lead_m_per_degree", 0.0);
    declare_parameter<double>("min_position_deg", -550.0);
    declare_parameter<double>("max_position_deg", 500.0);
```

`on_configure()` reads them only in the linear branch (line 230), so nothing else changes.

**Test (Claude):** `TravelLimitsDeclaredForAngularDrive` after
`AngularDriveLimitsOverrideWavemakerMeterBounds` in `test_controller_node.cpp`. An angular node
has both parameters. After switching it to `linear` with travel 0.2–0.3 m, it configures to
`inactive`; today that throws.

## 4. Bridge interface and clean-up (items 31, 32): done

**`rig_controller/src/bridge_node.cpp`**, the subscriptions and the service, lines 92–108.
`command_qos` is declared at line 81 (`const auto command_qos = rclcpp::QoS(10).reliable();`).

```cpp
    watch_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {watch();});

    height_subscription_ = create_subscription<std_msgs::msg::Float64>(
      "height", command_qos,                                                      // CHANGED: 10 -> command_qos
      std::bind(&BridgeNode::height_callback, this, std::placeholders::_1));
    period_subscription_ = create_subscription<std_msgs::msg::Float64>(
      "period", command_qos,                                                      // CHANGED
      std::bind(&BridgeNode::period_callback, this, std::placeholders::_1));
    stop_subscription_ = create_subscription<std_msgs::msg::Bool>(
      "stop", command_qos,                                                        // CHANGED
      std::bind(&BridgeNode::stop_callback, this, std::placeholders::_1));
    start_subscription_ = create_subscription<std_msgs::msg::Bool>(
      "start", command_qos, [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data) {
          start();
        }
      });
    // Topic `stop` from the web page; service `stop_wave` from the terminal.     // NEW
    stop_service_ = create_service<std_srvs::srv::Trigger>(
      "stop_wave",                                                                // CHANGED: "stop" -> "stop_wave"
      [this](
        std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service,
        std::shared_ptr<rmw_request_id_t> request_id,
```

**`rig_controller/src/controller_node.cpp`**, `on_configure()`, line 192:

```cpp
    wavemaker_type_ = get_parameter("wavemaker_type").as_string();
    driver_address_ = get_parameter("driver_address").as_string();   // REMOVE
    wavemaker_position_offset_ = get_parameter("upright_position_m").as_double();
    upright_is_minimum_ = get_parameter("upright_is_minimum").as_bool();
```

Same file, the members, line 1408:

```cpp
  std::string rig_{"wavemaker"};
  std::string wavemaker_type_;
  std::string driver_address_;   // REMOVE
  double travel_minimum_{0.0};
  double travel_maximum_{0.0};
```

Same file, the end of `ControllerNode`, line 1466. Remove the blank line and the two
commented-out members:

```cpp
  ActuatorFactory actuator_factory_;
  std::unique_ptr<rig_controller::Actuator> actuator_;
                                                          // REMOVE (the blank line)
  // std::unique_ptr<WavemakerDriver> driver_;            // REMOVE
  // rclcpp::TimerBase::SharedPtr command_timer_;         // REMOVE
};

int main(int argc, char ** argv)
```

Keep `declare_parameter<std::string>("driver_address", "");` in the constructor (line 93):
`IndraDriveActuator` reads it.

**`package.xml`, line 8, in all nine:** `rig_controller`, `rig_interfaces`, `rig_web`,
`wavemaker_bringup`, `oscillator_bringup`, `wave_probe`, `wave_probe_interfaces`,
`drivers/mgate5101_driver`, `drivers/linmot_serial_driver`. For example `rig_controller/package.xml`:

```xml
  <version>0.0.0</version>
  <description>Lifecycle controller for the lab rigs: wavemakers, and the LinMot oscillator.</description>
  <maintainer email="vebjorn.steinsholt@ntnu.no">hydrolab-linux</maintainer>
  <license>TODO: License declaration</license>   <!-- REMOVE -->
  <license>Apache-2.0</license>                  <!-- NEW: or the license you choose -->

  <buildtool_depend>ament_cmake</buildtool_depend>
```

Some say `<license>TODO</license>`; replace that line the same way. `Apache-2.0` (recommended
2026-12-02): the repository is already public on GitHub, and without a license nobody may use
the code. It is the ROS default and has a patent grant. Claude adds the `LICENSE` file (the
Apache-2.0 text) and a `NOTICE` with `Copyright 2026 NTNU` at the repository root.

**Test (Claude):** `test_bridge_node.cpp` line 151, the client becomes
`create_client<std_srvs::srv::Trigger>("stop_wave")`.

## 5. Rig check (ladertanken, after merging)

Claude adds this to `rpi/README.md`, *Rig test*:

1. **36.** Start the service. The journal shows `Soft stop connected` during the activation, and
   no `No Soft stop message received` after `Managed nodes are active`. Stop and start twice
   more.
2. **36, idle.** Leave the page open without motion for 30 min. Note any
   `No Soft stop message received` with its time, and whether `soft_stop` logged anything around
   it (the 2026-11-05 09:32 case). With 56, the journal also gives the gap's length.
3. **29.** Start the fastest lab wave (1/15 at 1.3 s, 17.1 cm, about 170 rpm), then
   `systemctl stop` mid-wave. The journal's `Drive disabled in N s` gives the standstill time
   from full speed. If it is above 2 s, raise `disable_timeout_ms` to 2 × the measured value.
   Passed 2026-12-08: 0.04 s in the third full period. The cancel's `halt()` holds the last target
   before `stop()` runs, so the paddle is already still when the timer starts; 3000 ms stays.
4. **31.** `ros2 service call $NS/stop_wave std_srvs/srv/Trigger` stops a running wave; Stop on
   the page still works.
5. **55.** The `Drive status` line on the vertical oscillator says `mm` and `10 mm/min`.

## 6. Documentation (Claude)

- `LAB_PERSONNEL.md`: a `disable_timeout_ms` row in the driver parameters table (line 120); "Declared
  for every drive; ignored for an angular drive" in the travel row (line 84); `stop` (service)
  becomes `stop_wave` in the bridge table (line 437) and the text (line 472).
- `TODO.md`: remove 29, 30, 31, 32 and 36 (36 after its rig check).

## Out of scope

- The LinMot's `disable()`: it has its own `step_timeout_ms` of 2000.
- Moving the fault timer out of the default group. After 36's fix it only delays the liveness
  check and the fault handling until a transition ends. Revisit if the rig check shows a fault
  handled late.
- Item 36's investigation (how the cause was found): `git show 89ad9e4:controller_fixes_sketch.md`.
