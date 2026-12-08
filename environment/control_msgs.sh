# A user-local ROS binary package may not provide a top-level setup script.
# Load the dependency found at build time; never choose a ROS domain here.
_piper_prefix="${COLCON_CURRENT_PREFIX:-${AMENT_CURRENT_PREFIX:-}}"
if [ -f "$_piper_prefix/share/piper_control/control_msgs_path.txt" ]; then
  IFS= read -r _piper_msgs_relative < "$_piper_prefix/share/piper_control/control_msgs_path.txt"
  _piper_msgs_prefix="$_piper_prefix/$_piper_msgs_relative"
  if [ -f "$_piper_msgs_prefix/share/control_msgs/local_setup.sh" ]; then
    _piper_saved_ament_prefix="${AMENT_CURRENT_PREFIX:-}"
    AMENT_CURRENT_PREFIX="$_piper_msgs_prefix"
    . "$_piper_msgs_prefix/share/control_msgs/local_setup.sh"
    AMENT_CURRENT_PREFIX="$_piper_saved_ament_prefix"
  fi
fi
unset _piper_prefix _piper_msgs_relative _piper_msgs_prefix _piper_saved_ament_prefix
