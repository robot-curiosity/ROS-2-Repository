#!/usr/bin/env bash
# Downloads the official SO-101 MuJoCo model at a pinned commit (not committed here).
set -euo pipefail
cd "$(dirname "$0")"
[ -f models/SO-ARM100/Simulation/SO101/scene.xml ] && exit 0
rm -rf models && mkdir -p models && cd models
git clone -q --filter=blob:none --no-checkout https://github.com/TheRobotStudio/SO-ARM100.git
cd SO-ARM100
git sparse-checkout set Simulation/SO101
git checkout -q 141aea7bcac2744d92998e30268c413202a56f96
