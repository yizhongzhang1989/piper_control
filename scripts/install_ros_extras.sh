#!/usr/bin/env bash
# User-local alternative to installing ros2_control packages with sudo/rosdep.
# No device is opened; extracted packages remain outside version control.
set -eo pipefail
piper_extras_repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python3 - "$piper_extras_repo" <<'PY'
import os
from pathlib import Path
import re
import subprocess
import sys

root = Path(os.environ.get("PIPER_ROS_EXTRAS_ROOT", str(Path(sys.argv[1]) / ".runtime/ros_deps"))).resolve()
root.mkdir(parents=True, exist_ok=True)
packages = ["ros-humble-controller-manager", "ros-humble-joint-trajectory-controller",
            "ros-humble-joint-state-broadcaster", "ros-humble-forward-command-controller",
            "ros-humble-ros2controlcli", "ros-humble-control-msgs", "ros-humble-robot-state-publisher",
            "ros-humble-moveit-msgs"]
env = dict(os.environ, LC_ALL="C")
plan = subprocess.check_output(["apt-get", "-s", "install", *packages], text=True, env=env)
missing = re.findall(r"^Inst (\S+)", plan, re.M)
if missing:
    subprocess.run(["apt-get", "download", *missing], cwd=root, env=env, check=True)
    for package in root.glob("*.deb"):
        subprocess.run(["dpkg-deb", "-x", str(package), str(root)], check=True)
prefix = root / "opt/ros/humble"
if prefix.exists():
    (prefix / "local_setup.bash").write_text('''# Generated user-local ROS dependency underlay.
_piper_deps_prefix="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
for _piper_deps_setup in "$_piper_deps_prefix"/share/*/local_setup.bash; do
  [ ! -f "$_piper_deps_setup" ] || . "$_piper_deps_setup"
done
for _piper_deps_python in "$_piper_deps_prefix"/lib/python*/site-packages "$_piper_deps_prefix/../../../usr/lib/python3/dist-packages"; do
  if [ -d "$_piper_deps_python" ]; then
    ament_prepend_unique_value PYTHONPATH "$_piper_deps_python"
  fi
done
unset _piper_deps_prefix _piper_deps_setup _piper_deps_python
''')
print("ROS dependencies ready. Rebuild, then source install/setup.bash.")
PY
