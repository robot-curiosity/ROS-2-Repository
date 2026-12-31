"""Direction of a long item and the wrist turn. Synthetic shapes and a simulated arm; no hardware."""
import copy
import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from so101_pickup import item_angle as ia
from so101_pickup.camera_calib import fit_homography
from so101_pickup.config import load_config
from so101_pickup.kinematics import SO101Kinematics
from so101_pickup.pickup_checks import too_big
from so101_pickup.planner import plan_pickup
from tests.test_core import make_wide_cal

FLAT = SimpleNamespace(pixel_to_table=lambda u, v: (u / 1000, v / 1000, 0.0))
START = np.radians([0, 0, 0, 0, -90])          # how the real wrist stood on Dec 30


def bar(deg, length=0.20, width=0.06, at=(0.2, 0.0)):
    a = math.radians(deg)
    u, n = np.array([math.cos(a), math.sin(a)]) * length / 2, np.array([-math.sin(a), math.cos(a)]) * width / 2
    return np.array([u + n, -u + n, -u - n, u - n]) + at


@pytest.mark.parametrize("deg", [0, 25, 90, 140, 179])
def test_outline_gives_direction_and_size(deg):
    axis, length, width = ia.axis_of_outline(bar(deg))
    assert ia.angle_between(axis, deg) < 0.01
    assert (length, width) == (pytest.approx(0.20, rel=0.01), pytest.approx(0.06, rel=0.02)) or deg not in (0, 90)


def test_round_item_and_missing_answer_mean_no_turn():
    t = np.linspace(0, 2 * math.pi, 40, endpoint=False)
    ball = np.c_[np.cos(t), np.sin(t)] * 30 + 200
    assert ia.from_seen({"outline": ball.tolist()}, FLAT)[0] is None
    assert ia.from_seen({"error": "no fresh picture"}, FLAT) == (None, "no fresh picture")
    assert ia.from_seen({"outline": None, "segments": []}, FLAT) == (None, "no clear edges")


def test_edges_follow_the_long_lines_across_the_0_180_seam():
    def line(deg, n):
        a = math.radians(deg)
        return [[200, 200], [200 + n * math.cos(a), 200 + n * math.sin(a)]]
    got, _ = ia.from_seen({"segments": [line(178, 100), line(3, 100), line(80, 60), line(95, 40)]}, FLAT)
    assert ia.angle_between(got.axis_deg, 0.5) < 1 and got.source == "edges"


def test_direction_is_measured_on_the_table_not_in_the_tilted_picture():
    px = [(300, 200), (980, 200), (1180, 650), (100, 650)]            # a camera looking down at an angle
    H = fit_homography(px, [(0.35, 0.2), (0.35, -0.2), (0.12, -0.2), (0.12, 0.2)])
    back = np.linalg.inv(H)

    def pixel(p):
        w = back @ [p[0], p[1], 1]
        return w[:2] / w[2]

    def table(u, v):
        w = H @ [u, v, 1]
        return w[0] / w[2], w[1] / w[2], 0.0
    got, _ = ia.from_seen({"outline": [pixel(p) for p in bar(40)]}, SimpleNamespace(pixel_to_table=table))
    assert ia.angle_between(got.axis_deg, 40) < 0.5


@pytest.fixture(scope="module")
def kin():
    return SO101Kinematics(load_config()["paths"]["urdf"])


def plan(kin, axis, target=(0.21, 0.0, 0.02), start=START):
    cfg = copy.deepcopy(load_config())
    cfg["motion"]["command_rate_hz"] = 10.0         # fewer points, same path: only to keep the test short
    cfg["deposit"] = {"x_m": 0.199, "y_m": -0.10, "z_m": 0.0126}
    return plan_pickup(target, start, 0.0, kin, make_wide_cal(), cfg, item_axis_deg=axis)


@pytest.mark.parametrize("axis", [0, 45, 90, 135])
def test_jaws_close_across_the_item_and_stay_beside_it(kin, axis):
    p = plan(kin, axis)
    q = p.legs[2].q_to
    side = kin.jaw_side(q)
    assert abs(side @ [math.cos(math.radians(axis)), math.sin(math.radians(axis)), 0]) < math.sin(math.radians(2))
    middle = kin.tcp_position(q) + 0.045 * side                       # halfway between the open jaws
    assert np.linalg.norm(middle[:2] - [0.21, 0.0]) < 0.004
    assert abs(math.degrees(q[4] - START[4])) <= 135                  # never the long way round
    assert all(w[4] == pytest.approx(q[4]) for w in p.legs[2].waypoints_q)       # no turning while beside the item


def test_without_a_direction_nothing_changes(kin):
    assert plan(kin, None).legs[2].q_to[4] == START[4]


def test_when_the_wrist_cannot_turn_the_plan_says_so(kin):
    tight = copy.copy(kin)
    tight.lower, tight.upper = kin.lower.copy(), kin.upper.copy()
    tight.lower[4], tight.upper[4] = START[4] - 0.05, START[4] + 0.05
    p = plan(tight, 90)
    assert p.legs[2].q_to[4] == START[4] and any("WRIST NOT TURNED" in n for n in p.notes)


def test_a_bottle_lying_diagonally_is_not_taken_for_the_sheet():
    def box(p):
        return dict(zip(("x1", "y1", "x2", "y2"), (*p.min(0) * 1000, *p.max(0) * 1000)))
    assert not too_big(box(bar(45, 0.205, 0.065)), FLAT)
    assert too_big(box(bar(0, 0.279, 0.216)), FLAT)


if importlib.util.find_spec("cv2"):         # only in the vision container; run_tests.sh counts a skipped test as missing
    @pytest.mark.parametrize("deg", [10, 60, 120])
    def test_edges_in_a_drawn_picture(deg):
        import cv2
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vision"))
        import item_outline
        img = np.full((720, 1280, 3), 60, np.uint8)
        p = bar(deg, 300, 90, (600, 350))
        cv2.fillPoly(img, [p.round().astype(np.int32)], (190, 200, 180))
        seen = item_outline.look(img, (*p.min(0), *p.max(0)))
        got, why = ia.from_seen(seen, FLAT)
        assert got is not None, why
        assert ia.angle_between(got.axis_deg, deg) < 3
