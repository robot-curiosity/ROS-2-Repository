"""M6 shelf tolerance: frame model, collision checker and router (fast)."""
import numpy as np
import pytest

from grasp_bench import scene
from shelf_tolerance import frame as fr

needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')


def test_boxes_follow_shelf_and_rail_height():
    a = {b.name: b for b in fr.boxes(fr.FrameParams(shelf_z=0.2005, rail_top_z=0.30))}
    b = {b.name: b for b in fr.boxes(fr.FrameParams(shelf_z=0.2155, rail_top_z=0.30))}
    assert abs(b['shelf'].center[2] - a['shelf'].center[2] - 0.015) < 1e-9
    assert a['top_front'].center[2] == b['top_front'].center[2]
    assert abs(a['top_front'].center[2] + fr.BAR / 2 - 0.30) < 1e-9
    assert a['mast'].center[:2] == fr.MAST_XY


def test_bin_moves_with_rail_x():
    a = {b.name: b for b in fr.boxes(fr.FrameParams())}
    b = {b.name: b for b in fr.boxes(fr.FrameParams(rail_x=0.40))}
    assert abs(b['top_front'].center[0] - a['top_front'].center[0] - 0.19) < 1e-9
    assert a['shelf'].center == b['shelf'].center


def test_short_rail_keeps_bars_above_floor():
    for b in fr.boxes(fr.FrameParams(rail_top_z=0.22)):
        if b.part not in ('frame', 'rail'):
            continue
        assert b.center[2] - b.half[2] >= fr.CLEARANCE - 1e-9


def test_hoop_only_when_asked():
    assert not [b for b in fr.boxes(fr.FrameParams()) if b.part == 'hoop']
    assert len([b for b in fr.boxes(fr.FrameParams(hoop_rise=0.08)) if b.part == 'hoop']) == 4


def test_release_and_pick_targets():
    p = fr.FrameParams(rail_top_z=0.25, rail_x=0.35)
    t = fr.release_targets(p)
    assert all(abs(z - 0.29) < 1e-9 for _, _, z in t)
    assert all(x < 0.35 and abs(y) < 0.21 - fr.BAR for x, y, _ in t)
    pick = fr.pick_targets()
    assert len(pick) == 25 and all(0.35 <= x <= 0.56 for x, _ in pick)


def test_tolerance_and_parking():
    rates = {180: 0.0, 190: 0.4, 200.5: 0.8, 210: 0.6, 225: 0.2}
    assert fr.tolerance_mm(rates) == (200.5, 210)
    assert fr.tolerance_mm({180: 0.1}) is None
    rs = [fr.RouteResult(200, 0.3, 0.4, 0.0, ok=True),
          fr.RouteResult(200, 0.3, 0.4, 0.1, ok=True),
          fr.RouteResult(200, 0.3, 0.5, 0.0, ok=True),
          fr.RouteResult(200, 0.3, 0.5, 0.1, ok=False)]
    assert fr.best_parking_x(rs) == (0.4, 1.0)


@needs_model
def test_checker_sees_mast_and_stow_is_free():
    from shelf_tolerance import route as rt
    chk = rt.Checker(fr.FrameParams())
    assert chk.hits([0, -90, 90, 60, 0], True) == set()
    # model +pan turns toward -y, where the camera mast stands
    assert 'mast' in chk.hits([100, -30, 50, 0, 0], False)


@needs_model
def test_rrt_connect_is_deterministic_and_free():
    from shelf_tolerance import route as rt
    chk = rt.Checker(fr.FrameParams())
    qa = np.array([0.0, -90.0, 90.0, 60.0, 0.0])
    qb = np.array([-60.0, -60.0, 70.0, 40.0, 0.0])
    p1 = chk.rrt_connect(qa, qb, np.random.default_rng(3))
    p2 = chk.rrt_connect(qa, qb, np.random.default_rng(3))
    assert p1 is not None and len(p1) == len(p2)
    assert np.allclose(p1[0], qa) and np.allclose(p1[-1], qb)
    for a, b in zip(p1[:-1], p1[1:]):
        assert not chk.path_hits(a, b, True)


@needs_model
def test_centred_bin_cannot_be_reached_within_pan_limit():
    from shelf_tolerance import route as rt
    p = fr.FrameParams(rail_x=0.21, rail_top_z=0.25)
    chk = rt.Checker(p)
    rel, solved = rt.release_poses(chk, fr.release_targets(p))
    assert rel == [] and solved == 0


def test_reach_map_mouth_fraction_and_best_rail():
    from shelf_tolerance import reach_map as rm
    reach = {(x, y): (0.30 <= x <= 0.34) for x in (0.2, 0.3, 0.34, 0.4)
             for y in (-0.1, 0.0, 0.1)}
    # rail at 0.45: mouth spans x 0.045..0.435 -> all 12 points
    assert rm.mouth_fraction(reach, 0.45) == (6, 12)
    # a bin far ahead has no grid point on its mouth
    assert rm.mouth_fraction(reach, 2.0) == (0, 0)
    best = rm.best_rail_x(reach)
    assert best is not None and best[1] > 0 and best[1] <= best[2]
    assert rm.best_rail_x({(0.0, 0.0): False}) is None


def test_reach_map_summary_columns():
    from shelf_tolerance import reach_map as rm
    rows = [{'shelf_mm': 200.5, 'release_z_m': 0.3, 'x_m': x, 'y_m': 0.0,
             'free': int(x == 0.3)} for x in (0.2, 0.3, 0.4)]
    s = rm.summarize(rows)
    assert len(s) == 1 and s[0]['free_points'] == 1
    assert s[0]['min_x_m'] == 0.3 == s[0]['max_x_m']


def test_reach_map_read_roundtrip(tmp_path):
    from shelf_tolerance import reach_map as rm
    rows = [{'shelf_mm': 200.5, 'release_z_m': 0.3, 'x_m': 0.56,
             'y_m': -0.04, 'free': 1}]
    p = str(tmp_path / 'r.csv')
    rm._write(p, rows)
    assert rm._read(p) == rows
