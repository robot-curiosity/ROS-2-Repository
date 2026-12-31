"""Aiming helper: jaw centring always, the full command only with so101_pickup in the checkout."""
import importlib.util
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('arm_aim', ROOT / 'tools/arm_aim.py')
aim = importlib.util.module_from_spec(spec)
spec.loader.exec_module(aim)
SO101 = ROOT / 'so101_pickup'


def test_object_sits_midway_between_the_jaws():
    x, y = aim.fixed_tip(0.20, -0.02, 0.045)
    assert math.hypot(x - 0.20, y + 0.02) == pytest.approx(0.045)
    # the line from the jaw to the object is square to the arm's direction
    dx, dy = x - aim.PAN_AXIS_X_M, y
    assert dx * (0.20 - x) + dy * (-0.02 - y) == pytest.approx(0.0, abs=1e-9)
    with pytest.raises(ValueError):
        aim.fixed_tip(0.05, 0.0, 0.045)


@pytest.mark.skipif(not (SO101 / 'so101_pickup').is_dir(), reason='needs so101_pickup (PR #88)')
def test_matches_the_commands_used_on_the_real_arm():
    sys.path.insert(0, str(SO101))
    from so101_pickup.kinematics import SO101Kinematics
    kin = SO101Kinematics(SO101 / 'upstream/SO101/so101_new_calib.urdf')
    tip = aim.fixed_tip(0.272, -0.008, 0.045)
    got = aim.command(kin, (*tip, 0.030), 15.0)
    want = {'x': 0.2301, 'y': 0.0320, 'z': 0.0088, 'tilt_deg': 3.5}      # sent on Dec 24, 2026, 3:33 PM
    assert all(got[k] == pytest.approx(v, abs=2e-3) for k, v in want.items())
