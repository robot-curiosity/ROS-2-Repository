#!/bin/bash
# Build the mounted repository (a few seconds), then run the command.
set -e
. /opt/ros/jazzy/setup.bash
mkdir -p /ws
cd /ws
if ! colcon build --base-paths /repo/src --packages-select trash_vision \
        > /ws/build.log 2>&1; then
    cat /ws/build.log >&2
    exit 1
fi
. /ws/install/setup.bash
cd /repo
exec "$@"
