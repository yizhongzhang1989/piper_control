#!/usr/bin/env bash
# Build this module's ROS entry points and native driver; never start devices.
set -eo pipefail
piper_build_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$piper_build_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash" ]]; then
  source "$piper_build_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash"
fi
for piper_dependency in hardware_interface controller_interface controller_manager_msgs controller_manager joint_trajectory_controller joint_state_broadcaster forward_command_controller ros2controlcli; do
  if [[ -f "$piper_build_root/.runtime/ros_deps/opt/ros/humble/share/$piper_dependency/local_setup.bash" ]]; then
    source "$piper_build_root/.runtime/ros_deps/opt/ros/humble/share/$piper_dependency/local_setup.bash"
  fi
done
cd "$piper_build_root"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
export MAKEFLAGS="${MAKEFLAGS:--j$CMAKE_BUILD_PARALLEL_LEVEL}"
colcon build --symlink-install --base-paths . vendor/Piper_workspace/src \
  --packages-up-to piper_control --parallel-workers 2 "$@" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING="${PIPER_BUILD_TESTING:-OFF}" \
  -DPython3_EXECUTABLE=/usr/bin/python3
