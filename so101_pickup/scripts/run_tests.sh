#!/usr/bin/env bash
# Every test: one pytest process per file (test_core.py, the slow one, per test), 3 at a time.
# Fails if anything fails, and checks that every collected test actually ran.
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
PY=~/robot-arm/.venv/bin/python; OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
$PY -m pytest --collect-only -q -p no:cacheprovider tests >"$OUT/all" 2>&1 || { cat "$OUT/all"; exit 1; }
{ grep '^tests/test_core.py::' "$OUT/all"; ls tests/test_*.py | grep -v test_core; } | nl -w1 -s' ' |
  xargs -P 3 -L 1 bash -c "$PY -m pytest -q -p no:cacheprovider \"\$1\" >$OUT/r\$0 2>&1 || echo \"\$1\" >>$OUT/failed"
if [ -s "$OUT/failed" ]; then for f in "$OUT"/r*; do grep -q failed\\\|error "$f" && tail -40 "$f"; done; echo "FAILED: $(cat "$OUT/failed")"; fi
want=$(grep -c '::' "$OUT/all"); got=$(cat "$OUT"/r* | grep -oE '[0-9]+ passed' | awk '{s+=$1} END {print s+0}')
echo "$got of $want tests passed"; [ ! -s "$OUT/failed" ] && [ "$got" = "$want" ]
