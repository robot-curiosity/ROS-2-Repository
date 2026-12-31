"""Fail-closed lock in front of the servo serial port.

FeetechBus calls `require_unlocked(port)` before it touches anything. The port opens only
if BOTH independent keys are valid; every other outcome (missing file, bad syntax, wrong
type, expired, unexpected exception) raises HardwareLocked:

  1. config/settings.toml (the repository copy; SO101_CONFIG is ignored here on purpose)
         [hardware_lock]
         servo_bus_enabled = true
  2. an unlock file outside the repository, written by the operator, naming the port and an
     expiry at most MAX_UNLOCK_S ahead:
         {"port": "<bus.port>", "expires_unix": 1790000000, "operator": "name"}

No code in this project writes either key. The [physical] gates are a separate, later check
for motion; read-only servo access needs this lock open too.

Scope: this protects every path through FeetechBus. It cannot stop other software (e.g.
lerobot) or another user process from opening the device. Only 12 V off / USB unplugged can.
"""
from __future__ import annotations

import json
import math
import time
import tomllib
from pathlib import Path

LOCK_CONFIG = Path(__file__).resolve().parents[1] / "config" / "settings.toml"
UNLOCK_FILE = Path("/home/christopherg/so101-data/servo_bus_unlock.json")
MAX_UNLOCK_S = 4 * 3600


class HardwareLocked(Exception):
    """Deliberately NOT a BusError: code that tolerates bus faults must not swallow this."""


def _problem(port: str) -> str | None:
    cfg = tomllib.loads(LOCK_CONFIG.read_text())
    if cfg["hardware_lock"]["servo_bus_enabled"] is not True:
        return "servo_bus_enabled is not true in settings.toml"
    token = json.loads(UNLOCK_FILE.read_text())
    if token["port"] != port:
        return f"unlock file is for {token['port']!r}"
    if not isinstance(token["operator"], str) or not token["operator"].strip():
        return "unlock file names no operator"
    expires = token["expires_unix"]
    if type(expires) not in (int, float) or not math.isfinite(expires):
        return "unlock expiry is not a finite number"
    remaining = expires - time.time()
    if not 0 < remaining <= MAX_UNLOCK_S:
        return f"unlock expired or longer than {MAX_UNLOCK_S} s"
    return None


def require_unlocked(port: str) -> None:
    try:
        problem = _problem(port)
    except Exception as exc:  # fail closed on anything at all
        problem = f"{type(exc).__name__}: {exc}"
    if problem is not None:
        raise HardwareLocked(f"servo bus {port} is LOCKED ({problem}); see so101_pickup/hardware_lock.py")
