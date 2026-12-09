# Load the ros2_control underlay selected at build time (including user-local
# Debian packages). This module never chooses a ROS domain.
_piper_rc_prefix="${COLCON_CURRENT_PREFIX:-${AMENT_CURRENT_PREFIX:-}}"
if [ -f "$_piper_rc_prefix/share/piper_control/ros2_control_path.txt" ]; then
  IFS= read -r _piper_rc_relative < "$_piper_rc_prefix/share/piper_control/ros2_control_path.txt"
  _piper_rc_underlay="$_piper_rc_prefix/$_piper_rc_relative"
  _piper_rc_saved="${AMENT_CURRENT_PREFIX:-}"
  for _piper_rc_package in hardware_interface controller_interface controller_manager_msgs controller_manager joint_trajectory_controller joint_state_broadcaster forward_command_controller ros2controlcli; do
    if [ -f "$_piper_rc_underlay/share/$_piper_rc_package/local_setup.sh" ]; then
      AMENT_CURRENT_PREFIX="$_piper_rc_underlay"
      . "$_piper_rc_underlay/share/$_piper_rc_package/local_setup.sh"
    fi
  done
  AMENT_CURRENT_PREFIX="$_piper_rc_saved"
  # ament_python Debian packages may omit package-level setup scripts.
  for _piper_rc_python in "$_piper_rc_underlay"/lib/python*/site-packages; do
    if [ -d "$_piper_rc_python" ]; then
      ament_prepend_unique_value PYTHONPATH "$_piper_rc_python"
    fi
  done
  if [ -d "$_piper_rc_underlay/../../../usr/lib/python3/dist-packages" ]; then
    ament_prepend_unique_value PYTHONPATH "$_piper_rc_underlay/../../../usr/lib/python3/dist-packages"
  fi
fi
unset _piper_rc_prefix _piper_rc_relative _piper_rc_underlay _piper_rc_saved _piper_rc_package _piper_rc_python
