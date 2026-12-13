# Sketch: split `rig_controller` into more packages (TODO 71)

**Status (2026-12-13):** postponed (2026-12-03, confirmed 2026-12-13: all of it in one
refactor, not the Python half first); after TODO 61 and the rig-agnostic configuration. **Next:** check the imports again (the split follows them as of `481d695`).
Moved from TODO.md on 2026-12-07.

## The split

| Package | What goes in | Depends on | Runs on |
|---|---|---|---|
| `rig_actuators` (C++ library, new) | `actuator.hpp`, `drive_scale.hpp`, `indradrive_actuator.*`, `linmot_actuator.*`; tests `test_indradrive_actuator`, `test_linmot_actuator`, `fake_mgate.hpp` | `mgate5101_driver`, `linmot_serial_driver`, `rclcpp_lifecycle` | Pis |
| `rig_controller` (what stays) | `controller_node`, `bridge_node`, `wave_math.*`, `wave_trajectory.*`, `fake_controller.py`; their tests | `rig_actuators`, `rig_interfaces` | Pis |
| `rig_motion` (Python, new) | `rig_limits`, `motion_files`, `play_dat`, `generate_waves`, `generate_oscillations`; their tests | numpy, yaml | laptop and Pis |
| `rig_analysis` (Python, new) | `transfer_function`, `catman_bin`, `probe_calibration`, `gain_model` (79, written in `rig_controller` first), `wave_probe`'s `probe_bag_to_csv` | `rig_motion`, scipy, `rosbag2_py` | laptop |
| `soft_stop` (optional) | `soft_stop.py`, `test_soft_stop.py`, `test_launch_soft_stop.py` | gpiozero, `rclpy` | Pis |

## Order

`rig_motion` first (it sets the Python package layout, `ament_cmake_python`), then
`rig_analysis`, then `rig_actuators`. `ros2 run rig_controller …` changes package in the
docs, `rpi/soft_stop.sh`, the launch files and the `exec_depend`s. Details:
`git show 97e32cf:TODO.md`, item 71.
