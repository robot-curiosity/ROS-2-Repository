"""Fast checks of the R15 belief-map search (no full episodes)."""
import math

import numpy as np
import pytest

from dev_snapshot.ground_projection import CameraModel
from nav_bench import belief as bf
from nav_bench.method_belief import parse
from nav_bench.run import make_method

CAM = CameraModel()


def make_map(**kw):
    return bf.BeliefMap(3.7, 3.7, CAM, **kw)


def test_footprint_respects_the_camera_near_limit():
    fp = bf.footprint_offsets(CAM)
    r = np.hypot(fp[:, 0], fp[:, 1])
    assert r.min() > 0.6                 # nothing seen inside the near limit
    assert fp[:, 0].min() > 0.55
    assert fp[:, 2].max() == pytest.approx(bf.P_NEAR)
    assert fp[:, 2].min() >= bf.P_FAR - 1e-9


def test_seeing_lowers_belief_only_ahead_of_the_robot():
    m = make_map()
    before = m.belief().sum()
    m.see((0.0, 0.0, 0.0))
    assert m.belief().sum() < before
    ahead = m.look[(m.cx > 0.8) & (m.cx < 1.4) & (abs(m.cy) < 0.3)]
    behind = m.look[(m.cx < -0.5) & (m.cx > -2.0)]
    assert ahead.max() < 0.2
    assert behind.min() == 1.0


def test_look_never_goes_up_by_looking_twice():
    m = make_map()
    m.see((0.0, 0.0, 0.0))
    once = m.look.copy()
    m.see((0.0, 0.0, 0.0))
    assert np.array_equal(once, m.look)


def test_find_adds_prior_near_the_pick_and_reopens_the_look():
    m = make_map()
    m.see((0.0, 0.0, 0.0))
    seen = m.look[(m.cx > 0.9) & (m.cx < 1.1) & (abs(m.cy) < 0.15)].mean()
    m.note_find(1.0, 0.0, gain=4.0)
    near = (abs(m.cx - 1.0) < 0.2) & (abs(m.cy) < 0.2)
    far = (m.cx < -2.0)
    assert m.prior[near].min() > 4.0
    assert m.prior[far].max() < 1.01
    assert m.look[near].mean() > seen


def test_edge_bias_raises_the_prior_at_the_edge_only():
    m = make_map(edge_bias=2.0)
    centre = m.prior[abs(m.cx) < 0.5][abs(m.cy[abs(m.cx) < 0.5]) < 0.5]
    assert centre.max() < 1.03
    assert m.prior.max() > 2.5


def test_gain_is_larger_where_more_belief_is_unseen():
    m = make_map()
    pose = (0.0, 0.0, 0.0)
    full = m.gain([pose])
    m.see(pose)
    assert m.gain([pose]) < 0.25 * full


def search(**kw):
    return bf.BeliefSearch({'search_area_length': 8.0,
                            'search_area_width': 8.0}, camera=CAM, **kw)


def test_search_heads_for_the_unseen_part():
    s = search()
    s._ensure((0.0, 0.0, 0.0))
    s.map.look[:] = 0.05                       # everything looked at ...
    s.map.look[(s.map.cx < -1.5) & (s.map.cy > 1.5)] = 1.0   # ... but a corner
    s._pose = (0.0, 0.0, 0.0)
    x, y = s.choose((0.0, 0.0, 0.0))
    assert x < -0.5 and y > 0.5


def test_new_lap_when_almost_everything_is_seen():
    s = search()
    s._ensure((0.0, 0.0, 0.0))
    s.map.look[:] = 0.01
    s._pose = (0.0, 0.0, 0.0)
    s.choose((0.0, 0.0, 0.0))
    assert s.laps == 1
    assert s.map.look.min() == 1.0


def test_waypoints_stay_inside_the_area():
    s = search()
    s._ensure((0.0, 0.0, 0.0))
    assert all(abs(x) <= 3.7 + 1e-9 and abs(y) <= 3.7 + 1e-9
               for x, y in s._candidates())


def test_scan_turns_in_place_then_drives():
    s = search(scan=True)
    now, yaw = 0.0, 0.0
    s.step((0.0, 0.0, yaw), now)               # builds the map, starts a scan
    lin, ang = s.step((0.0, 0.0, yaw), now + 0.1)
    assert lin == 0.0 and ang == bf.SCAN_RATE
    turned = 0.0
    for k in range(400):
        now += 0.1
        yaw = math.atan2(math.sin(yaw + bf.SCAN_RATE * 0.1),
                         math.cos(yaw + bf.SCAN_RATE * 0.1))
        lin, ang = s.step((0.0, 0.0, yaw), now)
        turned += bf.SCAN_RATE * 0.1
        if not (lin == 0.0 and ang == bf.SCAN_RATE):
            break
    assert 2 * math.pi - 0.2 <= turned <= 2 * math.pi + 0.3
    assert s.scans == 1


def test_scan_is_dropped_when_the_search_was_interrupted():
    s = search(scan=True)
    s.step((0.0, 0.0, 0.0), 0.0)
    s.step((0.0, 0.0, 0.0), 0.1)
    assert s._scan_left > 0
    s.step((0.0, 0.0, 0.0), 5.0)               # away for 5 s (picking)
    assert s._scan_left == 0.0


def test_note_find_needs_a_gain():
    s = search(find_gain=0.0)
    s._ensure((0.0, 0.0, 0.0))
    p = s.map.prior.copy()
    s.note_find()
    assert np.array_equal(p, s.map.prior)
    s2 = search(find_gain=4.0)
    s2._ensure((0.0, 0.0, 0.0))
    s2._pose = (0.0, 0.0, 0.0)
    s2.note_find()
    assert s2.map.prior.max() > 4.0


def test_method_names_parse():
    assert parse('belief') == {'find_gain': 0.0, 'scan': False,
                               'edge_bias': 0.0}
    assert parse('belief:find=4,scan=1,edge=2') == {
        'find_gain': 4.0, 'scan': True, 'edge_bias': 2.0}
    with pytest.raises(ValueError):
        parse('belief:bogus=1')
    assert make_method('belief:find=4').options['find_gain'] == 4.0


def test_one_short_episode_runs_and_scans():
    from nav_bench import sim, world as wl
    w = wl.make_world('open_yard', 'dense', 1000)
    m = make_method('belief:find=4,scan=1')
    row = sim.Episode(w, m, sim.SimParams(duration_s=90.0), seed=1000).run()
    assert row['distance_m'] > 1.0
    assert m.bm._search.scans >= 1
