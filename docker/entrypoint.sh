#!/usr/bin/env bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [ -f /opt/auto_mcp/setup.bash ]; then
    source /opt/auto_mcp/setup.bash
fi
if [ -f /workspaces/ros_ws/install/setup.bash ]; then
    source /workspaces/ros_ws/install/setup.bash
fi
exec "$@"
