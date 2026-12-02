#!/usr/bin/env bash
set -eo pipefail

# Refuse domain 0: the probe must be on the rig's domain, and 0 is anyone's
[[ -n "$ROS_DOMAIN_ID" && "$ROS_DOMAIN_ID" != 0 ]] || { echo "set ROS_DOMAIN_ID" >&2; exit 1; }
# The rig the probe stands in: its topics go under /wavemakers/$WAVEMAKER
[[ -n "$WAVEMAKER" ]] || { echo "set WAVEMAKER (e.g. ladertanken)" >&2; exit 1; }

source /opt/ros/jazzy/setup.bash
source "$HOME/ros_ws/install/setup.bash"

params_file="$(ros2 pkg prefix --share wave_probe)/config/wave_probe.yaml"
ros_args=(-r __ns:="/wavemakers/$WAVEMAKER" --params-file "$params_file")
# Unset: the yaml's air_temp_c. Set it before the zero: 0.5 mm per °C at 0.29 m
if [[ -n "$AIR_TEMP_C" ]]; then
  ros_args+=(-p air_temp_c:="$AIR_TEMP_C")
  echo "AIR_TEMP_C=$AIR_TEMP_C: from /etc/default/probe, not wave_probe.yaml"
fi

echo "hydrolab_rigs $(git -C "$HOME/ros_ws/src/hydrolab_rigs" describe --always --dirty --exclude='*' 2>/dev/null || echo unknown)"
# exec: systemd's SIGINT must reach the node, not bash
exec ros2 run wave_probe wave_probe_node --ros-args "${ros_args[@]}"
