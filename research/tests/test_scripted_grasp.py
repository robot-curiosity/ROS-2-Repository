"""Scripted grasp families (R4): grids, yaw geometry, IK and one episode."""
import math

import pytest

from grasp_bench import objects as ob
from grasp_bench import scene
from grasp_bench import scripted as sc

needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')


def test_every_family_has_a_grid_and_a_preset():
    for family in sc.FAMILIES:
        points = sc.grid_points(family)
        assert 2 <= len(points) <= 24
        assert len({tuple(sorted(p.items())) for p in points}) == len(points)
        policy = sc.Scripted(family, points[0])
        assert policy.name == 'scripted_' + family


def test_long_axis_angle_by_shape():
    spec = ob.OBJECTS
    assert sc.long_axis_angle(spec['can_upright'], 1.0) is None
    assert sc.long_axis_angle(spec['paper_ball'], 1.0) is None
    assert sc.long_axis_angle(spec['can_lying'], 0.0) == pytest.approx(math.pi / 2)
    assert sc.long_axis_angle(spec['can_crushed'], 0.3) == pytest.approx(0.3)


def test_yaw_estimate_is_seeded_and_zero_sigma_is_exact():
    ep = ob.sample_episode(1000, 'can_lying', 1)
    assert sc.est_yaw(ep, 0.0) == ep.yaw
    assert sc.est_yaw(ep, 20.0) == sc.est_yaw(ep, 20.0)
    assert sc.est_yaw(ep, 20.0) != ep.yaw


@needs_model
def test_ik_reaches_a_point_and_refuses_a_far_one():
    from grasp_bench import ik
    q = ik.solve([0.38, 0.0, 0.03], 90, 0)
    assert q is not None
    pos, approach, _ = ik.frame(q)
    assert abs(pos[0] - 0.38) < 0.01 and abs(pos[2] - 0.03) < 0.01
    assert approach[2] < -0.95
    assert ik.solve([0.65, 0.0, 0.03], 90, 0) is None   # reach ends near 0.57 m


@needs_model
def test_one_scripted_episode_runs_and_is_deterministic():
    from dev_snapshot import arm_logic as al
    from grasp_bench import sim as gs
    ep = ob.sample_episode(1002, 'can_lying', 0)
    out = []
    for _ in range(2):
        s = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
        info = sc.Scripted('yaw_aligned', {'z': 0.02, 'off': 0.04}).run(s)
        assert info['attempted'] == 1
        out.append(s.judge()['max_rise_m'])
    assert out[0] == out[1]
