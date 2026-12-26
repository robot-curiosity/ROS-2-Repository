#!/bin/bash
# Run a command in the robot's ROS 2 container.
#   docker/run.sh                                         a shell with ROS ready
#   docker/run.sh ros2 run trash_vision hardware_check
#   docker/run.sh ros2 launch trash_vision bringup.launch.py
# The first start builds the image, which needs about 6 GB free.
# --privileged: the nodes need GPIO, I2C and USB serial ports, also ones that
# are plugged in later. Do not run anything in it that you do not trust.
set -euo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image=curiosity:jazzy
if [ "${1:-}" = "--build" ] || ! docker image inspect "$image" > /dev/null 2>&1; then
    docker build -t "$image" "$repo/docker"
    [ "${1:-}" != "--build" ] || exit 0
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
tty=()
if [ -t 0 ] && [ -t 1 ]; then
    tty=(-it)
fi
[ $# -gt 0 ] || set -- bash
# --init and the host's network and IPC: Ctrl-C reaches the nodes, and
# containers started in two terminals see each other's topics.
exec docker run --rm --init "${tty[@]}" --privileged --network host --ipc host \
    "${mounts[@]}" "$image" "$@"
