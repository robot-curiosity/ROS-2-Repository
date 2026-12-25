"""M4: Christopher's mask planner as a method, small case set, tables (SIM ONLY)."""
import math
from dataclasses import replace
from pathlib import Path

import pytest

from grasp_bench import cases as cs
from grasp_bench import m4_table as mt4
from grasp_bench import objects as ob
from grasp_bench import run_cases as rc
from grasp_bench import scripted

cv2 = pytest.importorskip('cv2')
from grasp_bench import christopher as ch  # noqa: E402

CASES = Path(__file__).resolve().parents[1] / 'cases'


def _spec(name, scale=1.0):
    s = ob.OBJECTS[name]
    return replace(s, size=tuple(v * scale for v in s.size))


def test_mask_of_a_lying_can_is_a_rectangle_along_its_axis():
    spec = _spec('can_lying')
    mask, col0, row0 = ch.render(spec, 0.0, 0.30, 0.05)
    ys, xs = (mask > 0).nonzero()
    # yaw 0 lying cylinder: long axis is +y (yaw + 90 degrees)
    assert ys.max() - ys.min() + 1 == pytest.approx(121, abs=2)
    assert xs.max() - xs.min() + 1 == pytest.approx(66, abs=2)
    assert (xs.mean() + col0) / 1000 == pytest.approx(0.30, abs=0.001)
    assert (ys.mean() + row0) / 1000 == pytest.approx(0.05, abs=0.001)


def test_planner_closing_axis_matches_the_short_side():
    plan = ch.MaskPlanner()
    for yaw in (0.0, 0.6, -1.2, 2.5):
        ep = replace(ob.sample_episode(1000, 'can_crushed', 0), yaw=yaw,
                     x=0.45, y=-0.1, est_dx=0.0, est_dy=0.0)
        x, y, closing, width, _ = plan.propose(ep)
        short = math.degrees(yaw + math.pi / 2)         # across the long x side
        assert abs((closing - short + 90) % 180 - 90) < 1.5
        assert width == pytest.approx(2 * ep.spec.size[1] * 1000, abs=3.5)
        assert math.hypot(x - ep.x, y - ep.y) < 0.002


def test_planner_follows_the_estimate_not_the_truth():
    plan = ch.MaskPlanner()
    ep = replace(ob.sample_episode(1000, 'paper_ball', 0), x=0.40, y=0.0,
                 est_dx=0.005, est_dy=-0.003)
    x, y, _, _, _ = plan.propose(ep)
    assert x == pytest.approx(0.405, abs=0.002)
    assert y == pytest.approx(-0.003, abs=0.002)


def test_scripted_defaults_are_unchanged():
    pol = scripted.load_tuned('yaw_aligned')
    assert pol.closing_deg is None
    ep = ob.sample_episode(1000, 'can_lying', 2)
    assert pol.target_xy(ep) == (ep.est_x, ep.est_y)


def test_small_cases_are_deterministic_and_valid():
    def always(_x, _y):
        return True
    a = ch.make_small(6, reach=always)
    b = ch.make_small(6, reach=always)
    assert a == b
    doc = cs.document(a, 't')
    assert cs.check_document(doc) == []
    for c in a:
        n, w, h = c['object']['half_size_m']            # long side is x
        assert n >= w
        assert round(n * 2000) in ch.SMALL_LENGTH_MM
        assert round(w * 2000) in ch.SMALL_WIDTH_MM
        assert round(h * 2000) in ch.SMALL_HEIGHT_MM
        assert 0.005 <= c['object']['mass_kg'] <= 0.032
        assert c['object']['friction'] in ch.SMALL_MU


def test_committed_small_file_loads_into_episodes():
    cases = cs.load(CASES / 'small_150_reachable.json')
    assert len(cases) == 150
    ep = cs.episode_from_case(cases[0], 0.005, 'per_frame')
    assert ep.spec.name == 'small_box'
    assert ep.spec.size == tuple(cases[0]['object']['half_size_m'])


def test_parse_set_and_table_helpers():
    assert rc.parse_set('open=100,z=0.02') == {'open': 100.0, 'z': 0.02}
    assert rc.parse_set('') == {}
    assert mt4.parse_name('christopher_mask_small_per_frame_5mm') == (
        'christopher_mask', 'small', 'per_frame_5mm')
    assert mt4.parse_name('dev_baseline_full_none_0mm') is None
    assert mt4.overlap((0.1, 0.3), (0.3, 0.5))
    assert not mt4.overlap((0.1, 0.2), (0.3, 0.5))


def test_his_sim_table_reads_every_planner_and_skips_reruns(tmp_path):
    head = 'id,kind,width_mm,first_try,with_retries\n'
    for planner, first in (('his', 1), ('ours', 0)):
        name = 'grasp_bench_v2_m4_%s_planner_his_sim_offset5_mu0.3.csv' % planner
        (tmp_path / name).write_text(head + '0,box,22,%d,1\n1,box,22,1,1\n' % first)
    (tmp_path / 'grasp_bench_v2_m4_his_planner_his_sim_x.csv.rerun').write_text('x')
    rows = mt4.his_sim_rows(str(tmp_path))
    got = {r['file'].split('_planner')[0][-3:]: (r['first'], r['any']) for r in rows}
    assert got == {'his': (2, 2), 'urs': (1, 2)}
