#!/usr/bin/env bash
# The official SO-101 model (Apache 2.0) at a fixed commit, into sim/SO-ARM100 (not committed here).
set -euo pipefail
cd "$(dirname "$0")"
[ -f SO-ARM100/Simulation/SO101/so101_new_calib.xml ] && exit 0
rm -rf SO-ARM100
git clone -q --filter=blob:none --no-checkout https://github.com/TheRobotStudio/SO-ARM100.git
git -C SO-ARM100 sparse-checkout set Simulation/SO101
git -C SO-ARM100 checkout -q 141aea7bcac2744d92998e30268c413202a56f96
