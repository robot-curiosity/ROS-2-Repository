#!/usr/bin/env bash
# Copy the pure-Python dev modules nav_bench needs into research/dev_snapshot.
# Only the import lines are rewritten (trash_vision -> dev_snapshot) so the
# snapshot does not clash with the older src/trash_vision on this branch.
# Usage (from the repo root, after fetching dev):
#   git fetch --depth=1 origin "+refs/heads/dev:refs/remotes/origin/dev"
#   bash research/refresh_dev_snapshot.sh
set -euo pipefail
REF=${1:-origin/dev}
OUT=research/dev_snapshot
mkdir -p "$OUT"
for m in behavior_logic search_pattern safety_logic sonar_scheduler \
         ultrasonic_logic ground_projection detection_logic camera_footprint \
         arm_logic arm_kinematics arm_safety; do
  git show "$REF:src/trash_vision/trash_vision/$m.py" \
    | sed -E 's/from trash_vision import/from dev_snapshot import/; s/^import trash_vision\./import dev_snapshot./' \
    > "$OUT/$m.py"
done
git show "$REF:src/trash_vision/config/robot.yaml" > "$OUT/robot.yaml"
printf '"""Pinned copy of dev modules for nav_bench (see refresh_dev_snapshot.sh)."""\n' > "$OUT/__init__.py"
git rev-parse "$REF" > "$OUT/DEV_COMMIT"
echo "snapshot of $(cat $OUT/DEV_COMMIT)"
