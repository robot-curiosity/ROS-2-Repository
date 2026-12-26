#!/bin/bash
# Run a command in the robot's ROS 2 container.
#   docker/run.sh                                         a shell with ROS ready
#   docker/run.sh ros2 run trash_vision hardware_check
#   docker/run.sh ros2 launch trash_vision bringup.launch.py
# The first start builds the image (2.7 GB; have 6 GB free). While one command
# runs, the next ones join its container, so a second terminal sees its topics.
# --privileged: the nodes need GPIO, I2C and USB serial ports, also ones that
# are plugged in later. Do not run anything in it that you do not trust.
set -euo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image=curiosity:jazzy
if [ "${1:-}" = "--build" ] || ! docker image inspect "$image" > /dev/null 2>&1; then
    docker build -t "$image" "$repo/docker"
    [ "${1:-}" != "--build" ] || exit 0
fi
[ $# -gt 0 ] || set -- bash
tty=()
if [ -t 0 ] && [ -t 1 ]; then
    tty=(-it)
fi
if [ -n "$(docker ps -q -f 'name=^curiosity$')" ]; then
    exec docker exec "${tty[@]}" -e SKIP_BUILD=1 curiosity /entrypoint.sh "$@"
fi
mkdir -p "$HOME/curiosity_trials" "$HOME/curiosity_runs"
# Christopher's calibration and litter model, at the paths his settings use.
keep=(/home/christopherg/so101-data /home/christopherg/cleaning-robot/models)
mounts=(-v "$repo:/repo" -v /dev:/dev
        -v "$HOME/curiosity_trials:/root/curiosity_trials"
        -v "$HOME/curiosity_runs:/root/curiosity_runs")
for dir in "${keep[@]}"; do
    if [ -d "$dir" ]; then
        mounts+=(-v "$dir:$dir:ro")
    else
        echo "note: $dir not found, so not in the container" >&2
    fi
done
# --init: Ctrl-C reaches the nodes. Host network: the camera stream and the
# dashboard page work as if ROS ran directly on the Pi.
exec docker run --rm --init --name curiosity "${tty[@]}" --privileged --network host --ipc host \
    "${mounts[@]}" "$image" "$@"
