#!/bin/bash
# Build the mounted repository (a few seconds), then run the command.
# SKIP_BUILD is set when joining a container that is already running.
set -e
. /opt/ros/jazzy/setup.bash
mkdir -p /ws
cd /ws
if [ -z "${SKIP_BUILD:-}" ] && ! colcon build --base-paths /repo/src --packages-select trash_vision \
        > /ws/build.log 2>&1; then
    cat /ws/build.log >&2
    exit 1
fi
. /ws/install/setup.bash
# So that the first `ros2 topic` command already knows the running nodes.
[ -n "${SKIP_BUILD:-}" ] || ros2 daemon start > /dev/null 2>&1 || true
cd /repo
exec "$@"
