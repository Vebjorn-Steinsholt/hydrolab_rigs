#!/usr/bin/env bash
set -eo pipefail

# Refuse domain 0: anyone on the network could command the rig
[[ -n "$ROS_DOMAIN_ID" && "$ROS_DOMAIN_ID" != 0 ]] || { echo "set ROS_DOMAIN_ID" >&2; exit 1; }

#Which oscillator runs, for refuse_if_busy.sh and stop.sh (the env file can change meanwhile).
# Before sourcing ROS (about 0.5 s), so the wavemaker's unit finds it as soon as this unit is active.
if [[ ${RIG:-wavemaker} == oscillator && -n "$RUNTIME_DIRECTORY" ]]; then
  echo "${OSCILLATOR:-sloshing}" > "$RUNTIME_DIRECTORY/oscillator"
fi

source /opt/ros/jazzy/setup.bash
source "$HOME/ros_ws/install/setup.bash"

case "${RIG:-wavemaker}" in
  wavemaker)
    launch=(wavemaker_bringup lab.launch.py)
    args=(wavemaker:="$WAVEMAKER" port:="${PORT:-8080}" soft_stop:=false)
    [[ -n "$WATER_DEPTH" ]] && args+=(water_depth:="$WATER_DEPTH")
    ;;
  oscillator)
  osc="${OSCILLATOR:-sloshing}"
  launch=(oscillator_bringup oscillator.launch.py)
  args=(port:="${PORT:-8081}" oscillator:="$osc" soft_stop:=false)
  upright_var="${osc^^}_UPRIGHT_M"           # VERTICAL_UPRIGHT_M or SLOSHING_UPRIGHT_M
  if [[ -n "${!upright_var}" ]]; then
    args+=(upright_position_m:="${!upright_var}")
    echo "$upright_var=${!upright_var}: centre from /etc/default/oscillator, not oscillator.yaml"
  fi
  ;;
  *) echo "RIG must be wavemaker or oscillator, not '$RIG'" >&2; exit 1 ;;
esac
echo "hydrolab_rigs $(git -C "$HOME/ros_ws/src/hydrolab_rigs" describe --always --dirty --exclude='*' 2>/dev/null || echo unknown)"
# exec: systemd's SIGINT must reach ros2 launch, not bash.
# sigterm_timeout: launch escalates to SIGTERM after 5 s by default; give the controller time.
exec ros2 launch "${launch[@]}" "${args[@]}" sigterm_timeout:=20 sigkill_timeout:=5
