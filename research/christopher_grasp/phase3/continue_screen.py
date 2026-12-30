"""Finish the original 60-scene protocol, preserving the successful prefix."""

from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import shutil
from .screen import evaluate, freeze, CONDITIONS

if __name__ == "__main__":
    src = Path("runs/p3-mask-01")
    out = Path("runs/p3-mask-02")
    plan = json.loads((src / "protocol.json").read_text())
    cases = plan["cases"]
    rows = (src / "rows.jsonl").read_text().splitlines()
    assert len(rows) == 28 * 32 and plan["conditions"] == CONDITIONS
    assert all(json.loads(s)["id"] == i // 32 for i, s in enumerate(rows))
    freeze(out, **plan, prefix="28 complete cases from p3-mask-01")
    for p in src.glob("masks-*.npz"):
        shutil.copy(p, out)
    with ProcessPoolExecutor(6) as pool, (out / "rows.jsonl").open("x") as f:
        print(*rows, sep="\n", file=f, flush=True)
        for batch, _ in pool.map(evaluate, cases[28:]):
            for row in batch:
                print(json.dumps(row), file=f)
            f.flush()
