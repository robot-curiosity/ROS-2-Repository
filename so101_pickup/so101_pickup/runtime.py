"""Shared plumbing for the operator scripts: config, calibration files, logs, vision client."""
from __future__ import annotations

import json
import time
import urllib.request
from pathlib import Path

from .config import JOINT_ORDER, load_config
from .item_angle import ItemAngle, from_seen
from .joints import ArmCalibration
from .kinematics import SO101Kinematics

CFG = load_config()
CAL_DIR = Path(CFG["paths"]["calibration_dir"])
LOG_DIR = Path(CFG["paths"]["log_dir"])
JOINT_CAL_PATH = CAL_DIR / "joints.json"
CAMERA_CAL_PATH = CAL_DIR / "camera_table.json"
IDS = {n: CFG["joints"][n]["id"] for n in JOINT_ORDER}


def kinematics() -> SO101Kinematics:
    return SO101Kinematics(CFG["paths"]["urdf"])


def load_joint_cal() -> ArmCalibration:
    if not JOINT_CAL_PATH.exists():
        raise SystemExit(f"no joint calibration at {JOINT_CAL_PATH}; run scripts/joint_probe.py first")
    return ArmCalibration.load(JOINT_CAL_PATH)


def append_jsonl(name: str, record: dict) -> Path:
    p = LOG_DIR / name
    record = {"time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), **record}
    with open(p, "a") as f:
        f.write(json.dumps(record, default=float) + "\n")
    return p


def vision_state(timeout: float = 1.0) -> dict:
    url = f"http://127.0.0.1:{CFG['vision']['http_port']}/target"
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


def item_outline(u: float, v: float, timeout: float = 15.0) -> dict:
    """Outline or edges of the detected item nearest that pixel (vision/item_outline.py)."""
    url = f"http://127.0.0.1:{CFG['vision']['http_port']}/outline?u={u:.1f}&v={v:.1f}"
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


def item_angle(u: float, v: float, cam) -> tuple[ItemAngle | None, str]:
    """(angle, "") or (None, why). Never raises: without an angle the wrist just stays as it is."""
    try:
        return from_seen(item_outline(u, v), cam)
    except (OSError, ValueError) as exc:
        return None, f"no outline from the vision service: {exc}"


def fresh_stable_target(max_wait_s: float = 5.0) -> tuple[dict | None, str]:
    """Return (state, '') with a fresh + stable selection, or (None, reason). Re-checks age here."""
    t_end = time.time() + max_wait_s
    reason = "timeout"
    while time.time() < t_end:
        try:
            st = vision_state()
        except Exception as exc:  # noqa: BLE001
            reason = f"vision service unreachable: {exc}"
            time.sleep(0.3)
            continue
        sel = st.get("selection") or {}
        age = time.time() - (st.get("frame_time") or 0)
        if st.get("error"):
            reason = st["error"]
        elif age > CFG["pickup"]["max_frame_age_s"]:
            reason = f"stale frame ({age:.2f}s)"
        elif not sel.get("stable"):
            reason = sel.get("reason", "no selection")
        else:
            return st, ""
        time.sleep(0.1)
    return None, reason


def confirm(prompt: str, word: str = "yes") -> bool:
    try:
        return input(f"{prompt} Type '{word}' to continue: ").strip() == word
    except EOFError:
        return False
