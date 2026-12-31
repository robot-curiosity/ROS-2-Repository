"""Load settings.toml (single source of configuration)."""
from __future__ import annotations

import os
import tomllib
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = PKG_ROOT / "config" / "settings.toml"

JOINT_ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM_JOINTS = JOINT_ORDER[:5]


def load_config(path: str | os.PathLike | None = None) -> dict:
    path = Path(path or os.environ.get("SO101_CONFIG", DEFAULT_CONFIG))
    with open(path, "rb") as f:
        cfg = tomllib.load(f)
    if list(cfg["joints"]) != JOINT_ORDER:
        raise ValueError(f"[joints] must list exactly {JOINT_ORDER} in order")
    for key in ("log_dir", "calibration_dir"):
        Path(cfg["paths"][key]).mkdir(parents=True, exist_ok=True)
    return fit_jaw(cfg)


def fit_jaw(cfg: dict, name: str | None = None) -> dict:
    """Put the values of the fitted moving jaw ([jaws.<name>]) over the common ones in [pickup] and [gripper]."""
    name = name or cfg["jaw"]["fitted"]
    if name not in cfg["jaws"]:
        raise ValueError(f"[jaw] fitted = {name!r}, but settings.toml only has {list(cfg['jaws'])}")
    cfg["jaw"]["fitted"] = name
    for group in ("pickup", "gripper"):
        cfg[group].update(cfg["jaws"][name].get(group, {}))
    return cfg
