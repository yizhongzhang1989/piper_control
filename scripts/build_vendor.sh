#!/usr/bin/env bash
# Compatibility entry point: use the same build and install tree as all ROS packages.
set -e
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/build_ros.sh" "$@"
