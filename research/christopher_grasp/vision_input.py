"""Offline cube request validation. Does not dispatch motion."""
import math
from goals import Detection, reachable


def decode(message, *, now, expected_id, ik):
    if not isinstance(message, dict) or message.get("schema") != "curiosity.cube.v1":
        raise ValueError("schema")
    required = {"request_id", "center_m", "frame", "captured_s", "calibration_id"}
    if not required.issubset(message):
        raise ValueError("missing_field")
    if any(not isinstance(message[k], str) or not message[k].strip()
           for k in ("request_id", "frame", "calibration_id")):
        raise ValueError("identifier")
    p = message["center_m"]
    if not isinstance(p, list) or len(p) != 3:
        raise ValueError("center")
    yaw = message.get("yaw_deg")
    values = [*p, now, message["captured_s"]]
    if yaw is not None:
        values.append(yaw)
    if any(type(x) not in (float, int) or abs(x) > 1e15 or not math.isfinite(x) for x in values):
        raise ValueError("invalid_number")
    if yaw is not None and not 0 <= yaw < 360:
        raise ValueError("yaw_range")
    detection = Detection(tuple(p), message["frame"], message["captured_s"], message["calibration_id"])
    placement = detection.placement(now, expected_id)
    if not reachable(ik, placement):
        raise ValueError("ik_rejected")
    return placement, yaw
