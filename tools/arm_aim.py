#!/usr/bin/env python3
"""Turn a place seen in a photo into a command for tools/arm_session.py.

Until the 9-dot calibration is done, the arm's own idea of its joint angles is several degrees off. On Dec 24, 2026
the photos showed by how much (ZERO_ERROR_DEG), and with that corrected the jaw tips landed within about 5 mm.
Christopher's arm only. Once `verify_fk.py fit` has passed, set all of them to 0.

    python3 tools/arm_aim.py --so101 so101_pickup OBJ_X OBJ_Y TIP_Z [--lean 30] [--half-gap 0.045]

Metres, arm base frame: x forward, y left, z up from the bottom of the base; the front edge of the base is at x = 0.065.
Prints the JSON for POST /move that puts the fixed jaw beside the object, with the moving jaw closing from the right.
"""
import argparse
import json
import math
from pathlib import Path
import sys

ZERO_ERROR_DEG = (0.0, -1.5, -5.5, -4.5, 0.0)   # real minus reported: pan, shoulder, elbow, wrist, roll
PAN_AXIS_X_M = 0.0388


def fixed_tip(x, y, half_gap):
    """Tip position (x, y) that centres the open jaws on an object, wrist at -90 deg."""
    dx = x - PAN_AXIS_X_M
    far = math.hypot(dx, y)
    if half_gap >= far:
        raise ValueError('object is too close to the pan axis')
    angle = math.atan2(y, dx) + math.asin(half_gap / far)
    reach = math.sqrt(far ** 2 - half_gap ** 2)
    return PAN_AXIS_X_M + reach * math.cos(angle), reach * math.sin(angle)


def command(kin, tip, lean_deg, roll_deg=-90.0, zero_error_deg=ZERO_ERROR_DEG):
    """Return the /move body that puts the REAL tip there with the REAL lean from straight down."""
    import numpy as np
    want = kin.solve(np.array(tip, dtype=float), tilt_rad=math.radians(lean_deg), wrist_roll=math.radians(roll_deg))
    if not want.ok:
        raise ValueError('out of reach: ' + want.message)
    q = np.array(want.q) - np.radians(zero_error_deg)
    p = kin.tcp_position(q)
    body = {'x': p[0], 'y': p[1], 'z': p[2]}
    body = {k: round(float(v), 4) for k, v in body.items()}
    return dict(body, tilt_deg=round(90 - math.degrees(q[1] + q[2] + q[3]), 1), roll_deg=roll_deg)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--so101', required=True, help="folder with Christopher's so101_pickup package (PR #88)")
    ap.add_argument('object_x', type=float)
    ap.add_argument('object_y', type=float)
    ap.add_argument('tip_z', type=float)
    ap.add_argument('--lean', type=float, default=30.0)
    ap.add_argument('--half-gap', type=float, default=0.045)
    a = ap.parse_args(argv)
    root = Path(a.so101).resolve()
    sys.path.insert(0, str(root))
    from so101_pickup.kinematics import SO101Kinematics
    kin = SO101Kinematics(root / 'upstream/SO101/so101_new_calib.urdf')
    print(json.dumps(command(kin, (*fixed_tip(a.object_x, a.object_y, a.half_gap), a.tip_z), a.lean)))


if __name__ == '__main__':
    main()
