"""Checks around one pickup: which item is within reach, did the arm or the item move, is it still on the table.
Pure logic; `read_state` is runtime.vision_state or a stand-in in tests."""
from __future__ import annotations

import math
import time

from .config import ARM_JOINTS
from .joints import RAD_PER_TICK
from .selection import Detection, TargetSelector

NEAR_DEPOSIT_M = 0.06       # an item this close to the drop point was already picked up
LEFT_ON_TABLE_PX = 25.0
MOVED_DEG = 2.0


def limit_to_calibration(kin, cal) -> None:
    """Narrow the model's joint limits to this arm's own, so that IK leans the wrist instead of asking for an angle
    the arm refuses (straight down needs the wrist within 2 degrees of the model's limit)."""
    for i, n in enumerate(ARM_JOINTS):
        j = cal.joints[n]
        lo, hi = sorted((j.to_rad(j.min_ticks), j.to_rad(j.max_ticks)))
        kin.lower[i], kin.upper[i] = max(kin.lower[i], lo), min(kin.upper[i], hi)


def outside_limits(q, kin) -> list[str]:
    return [f"{n} is at {math.degrees(v):.0f} deg, allowed {math.degrees(lo):.0f} to {math.degrees(hi):.0f}"
            for n, v, lo, hi in zip(ARM_JOINTS, q, kin.lower, kin.upper) if not lo <= v <= hi]


def arm_moved(planned: dict, now: dict) -> str | None:
    """Text naming the joint that moved most, or None. The first command would otherwise jump back there."""
    off = {n: math.degrees(abs(now[n] - planned[n]) * RAD_PER_TICK) for n in ARM_JOINTS}
    worst = max(off, key=off.get)
    return f"{worst} by {off[worst]:.1f} deg" if off[worst] > MOVED_DEG else None


def why_not_reachable(xy, cfg) -> str | None:
    ws, dep = cfg["workspace"], cfg["deposit"]
    x, y = xy
    if not (ws["x_min_m"] <= x <= ws["x_max_m"] and ws["y_min_m"] <= y <= ws["y_max_m"]):
        return "outside the reach box"
    if math.hypot(x - dep["x_m"], y - dep["y_m"]) < NEAR_DEPOSIT_M:     # False while the deposit is not set (nan)
        return "at the drop point"
    return None


def watch_reachable(read_state, cam, cfg, max_wait_s: float = 8.0, clock=time.time, sleep=time.sleep):
    """((detection, (x, y), frame_time), "") for an item the arm can reach, seen steadily, or (None, why).

    The detector follows its most confident hit, which may be a cable or an item out of reach. Here everything
    out of reach is left out first, and only then must one item stay put for `min_stable_frames` frames.
    """
    pk = cfg["pickup"]
    sel = TargetSelector(pk["min_stable_frames"], pk["max_target_jitter_px"], pk["min_confidence"], pk["max_frame_age_s"])
    end, last_id, why = clock() + max_wait_s, None, "no new camera frames"
    while clock() < end:
        try:
            st = read_state()
        except Exception as exc:  # noqa: BLE001
            why = f"vision service unreachable: {exc}"
            sleep(0.3)
            continue
        if st.get("error") or st.get("frame_id") == last_id:
            why = st.get("error") or why
            sleep(0.03)
            continue
        last_id = st.get("frame_id")
        near, skipped = [], []
        for d in st.get("detections", []):
            d = Detection(d["x1"], d["y1"], d["x2"], d["y2"], d["conf"], d.get("cls", 0))
            x, y, _ = cam.pixel_to_table(d.cx, d.cy)
            no = why_not_reachable((x, y), cfg)
            if no is None:
                near.append(d)
            elif d.conf >= pk["min_confidence"]:
                skipped.append(f"({x * 100:.0f}, {y * 100:.0f}) cm {no}")
        got = sel.update(near, st.get("frame_time") or 0.0, clock(), last_id)
        if got.stable:
            x, y, _ = cam.pixel_to_table(got.detection.cx, got.detection.cy)
            return (got.detection, (x, y), got.frame_time), ""
        why = got.reason + (f"; seen but not used: {', '.join(skipped)}" if skipped else "")
        sleep(0.03)
    return None, why


def left_on_table(read_state, px, cfg, frames: int = 3, max_wait_s: float = 3.0, clock=time.time, sleep=time.sleep) -> str:
    """After the lift: 'yes' if most of the next few pictures still show an item at its old spot, 'no', or 'unknown (why)'.
    Only pictures taken after this call count; one false hit must not make the arm open its jaws."""
    begin, last_id, hits, why = clock(), None, [], "no new camera frames"
    while len(hits) < frames and clock() - begin < max_wait_s:
        try:
            st = read_state()
        except Exception as exc:  # noqa: BLE001
            why = f"vision unreachable: {exc}"
            sleep(0.1)
            continue
        if st.get("error") or st.get("frame_id") == last_id or (st.get("frame_time") or 0) < begin:
            sleep(0.03)
            continue
        last_id = st.get("frame_id")
        hits.append(any(d["conf"] >= cfg["pickup"]["min_confidence"] and math.hypot(
            (d["x1"] + d["x2"]) / 2 - px[0], (d["y1"] + d["y2"]) / 2 - px[1]) < LEFT_ON_TABLE_PX
            for d in st.get("detections", [])))
    if len(hits) < frames:
        return f"unknown ({why})"
    return "yes" if 2 * sum(hits) > frames else "no"
