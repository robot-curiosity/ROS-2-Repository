"""Audit and publish the matched final evaluation."""

from pathlib import Path
import json
import sys

from .analysis import lines, summarize, write, compare
from .integrated import LEVELS, score
from .world import KINDS


def report(folder, out):
    rows = lines(folder / "rows.jsonl")
    cases = json.loads((folder / "protocol.json").read_text())["cases"]
    assert len(cases) == 150
    assert [(r["id"], r["kind"], r["condition"]) for r in rows] == [
        (c["id"], c["kind"], k) for c in cases for k in LEVELS
    ]
    groups = {}
    pairs = {}
    for name in LEVELS:
        sample = [r for r in rows if r["condition"] == name]
        assert all(1 <= len(r["trace"]) <= 3 for r in sample)
        for b in range(1, 4):
            g = [score(r, b) for r in sample]
            groups[name + "_" + str(b)] = summarize(g)
        pairs[name] = compare(g, [score(r, 1) for r in sample])
        for kind in KINDS:
            groups[name + "_" + kind] = summarize([r for r in g if r["kind"] == kind])
    write(out / "integrated.csv", groups)
    (out / "integrated-paired.json").write_text(json.dumps(pairs, indent=2))


if __name__ == "__main__":
    report(*map(Path, sys.argv[1:]))
