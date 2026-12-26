"""Pure helpers for scripts/bench_models.py."""
from __future__ import annotations

import numpy as np

_FLAGS = {0: "under-voltage now", 1: "frequency capped now", 2: "throttled now", 3: "soft temp limit now",
          16: "under-voltage since boot", 17: "frequency capped since boot",
          18: "throttled since boot", 19: "soft temp limit since boot"}


def summarize_latency(ms: list[float]) -> dict:
    if not ms:
        raise ValueError("no latency samples")
    a = np.asarray(ms, float)
    return {"n": len(a), "mean_ms": float(a.mean()), "median_ms": float(np.median(a)),
            "p95_ms": float(np.percentile(a, 95)), "min_ms": float(a.min()), "max_ms": float(a.max()),
            "std_ms": float(a.std()), "fps": 1000.0 / float(a.mean())}


def decode_throttled(text: str) -> list[str]:
    """`vcgencmd get_throttled` output -> active flag names."""
    bits = int(text.strip().split("=")[1], 16)
    return [name for bit, name in _FLAGS.items() if bits >> bit & 1]
