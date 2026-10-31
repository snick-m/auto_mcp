#!/usr/bin/env bash
set -eo pipefail
cd /workspaces/ros_ws
source /opt/ros/jazzy/setup.bash
# Invoke colcon with the virtualenv's Python so generated executables use it too.
exec python3 /usr/bin/colcon build --symlink-install --packages-select auto_mcp "$@"
