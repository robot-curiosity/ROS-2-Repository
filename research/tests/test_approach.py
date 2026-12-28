"""R19: steering laws and the approach method (SIM ONLY, fast)."""
import math

import pytest

from dev_snapshot import behavior_logic as bl
from nav_bench import approach as ap
from nav_bench import run as nrun
from nav_bench import sim
from nav_bench import world as wl
from nav_bench.method_approach import ApproachMethod, parse

P = {'pick_x': 0.48, 'tol_x': 0.03, 'gain': 2.0, 'max_turn': 0.8}


def drive(law, item, pose=(0.0, 0.0, 0.0), v_max=0.12, seconds=40.0):
    """Perfect-odometry unicycle driven by a law until the stop rule.

    Returns (item x, item y) in base_link at the end and the time taken.
    """
    x, y, th = pose
    dt = 0.1
    t = 0.0
    while t < seconds:
        tx, ty = bl.to_base((x, y, th), *item)
        if tx - P['pick_x'] <= P['tol_x'] and abs(ty) <= 0.05:
            break
        v, w = law.step((x, y, th), item, v_max, P)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        t += dt
    return bl.to_base((x, y, th), *item), t


def test_wrap_is_in_range():
    assert ap.wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert ap.wrap(-3 * math.pi) == pytest.approx(math.pi, abs=1e-9) or \
        ap.wrap(-3 * math.pi) == pytest.approx(-math.pi, abs=1e-9)


def test_settle_turns_in_place_when_arrived_but_off_centre():
    v, w = ap.settle(0.50, 0.10, P)
    assert v == 0.0 and w > 0.0
    assert ap.settle(0.90, 0.0, P) is None


def test_turn_drive_turns_first_then_drives():
    law = ap.TurnDrive()
    v, w = law.step((0, 0, 0), (1.0, 1.0), 0.12, P)      # item 45 deg left
    assert v == 0.0 and w > 0.0
    law = ap.TurnDrive()
    v, w = law.step((0, 0, 0), (1.5, 0.0), 0.12, P)      # straight ahead
    assert v > 0.0 and abs(w) < 1e-9


def test_polar_and_pursuit_go_forward_for_item_ahead():
    for law in (ap.Polar(), ap.Pursuit()):
        v, w = law.step((0, 0, 0), (1.5, 0.0), 0.12, P)
        assert v > 0.0 and abs(w) < 1e-6


def test_pursuit_turns_in_place_for_item_behind():
    v, w = ap.Pursuit().step((0, 0, 0), (-1.0, 0.3), 0.12, P)
    assert v == 0.0 and w != 0.0


@pytest.mark.parametrize('name', ['turn', 'polar', 'pursuit'])
@pytest.mark.parametrize('item', [(1.5, 0.0), (1.4, 0.5), (1.2, -0.6),
                                  (0.9, 0.1)])
def test_laws_reach_the_stand_off_point(name, item):
    law = ap.make_law(name)
    (tx, ty), t = drive(law, item)
    assert t < 40.0
    assert abs(tx - P['pick_x']) < 0.05
    assert abs(ty) < 0.06


def test_visual_pid_steers_towards_the_item_and_uses_the_derivative():
    pid = ap.VisualPid(kp=2.0, ki=0.0, kd=0.5)
    pid.update(0.2, 1.0)                    # item right of centre
    v, w = pid.step(0.2, P)
    assert w < 0.0 and 0.0 < v < 0.2        # turn right, slowed
    pid.update(0.1, 1.2)                    # error falling: derivative term
    assert pid.deriv == pytest.approx(-0.5)
    pid.update(0.1, 1.2)                    # same message again: no change
    assert pid.deriv == pytest.approx(-0.5)


def test_make_law_and_parse():
    assert ap.make_law('dev') is None
    with pytest.raises(ValueError):
        ap.make_law('nope')
    law, opts = parse('appr:polar,ka=3,lat=1,relook=3')
    assert law == 'polar' and opts == {'ka': 3.0, 'lat': 1.0, 'relook': 3.0}
    assert parse('appr:dev')[0] == 'dev'
    with pytest.raises(ValueError):
        parse('appr:bogus')


def test_dev_with_lat0_reproduces_dev_baseline():
    job = ('open_yard', 'dense', 2000, 120.0)
    a = nrun.run_one(('dev_baseline',) + job)
    b = nrun.run_one(('appr:dev,lat=0',) + job)
    for key in ('collected', 'picks_started', 'false_picks', 'distance_m',
                'collisions'):
        assert a[key] == b[key], key
    assert a['pick_errors'] == b['pick_errors']


def test_pick_errors_are_logged_at_the_stand_off_point():
    r = nrun.run_one(('appr:dev,lat=1', 'open_yard', 'dense', 2000, 150.0))
    pts = [q.split(':') for q in r['pick_errors'].split(';') if q]
    assert len(pts) == r['picks_started'] or \
        len(pts) == r['picks_started'] - 1     # last pick may be unfinished
    good = [(float(x), float(y)) for x, y in pts if x != 'nan']
    assert good
    for x, y in good:
        assert 0.3 < x < 0.7 and abs(y) < 0.2


def test_every_law_runs_a_short_episode_without_error():
    for name in ('turn', 'polar', 'pursuit', 'pid'):
        r = nrun.run_one(('appr:%s,lat=1' % name, 'open_yard', 'dense',
                          2001, 100.0))
        assert r['picks_started'] >= 0


def test_relook_stops_and_samples():
    m = ApproachMethod('dev', lat=1, relook=2)
    world = wl.make_world('open_yard', 'dense', 2000)
    sim.Episode(world, m, sim.SimParams(duration_s=100.0), seed=2000).run()
    assert m.stats['relooks'] >= 1
    assert m.stats['relook_samples'] >= 1


def test_full_blind_variant_changes_dev_parameters():
    m = ApproachMethod('dev', full=1)
    assert m.params['blind_trigger_floor_y'] == 0.0
    assert m.params['blind_max_distance'] >= 3.0


def test_relook_gate_rejects_samples_of_another_item():
    from nav_bench import interface as itf
    import numpy as np
    m = ApproachMethod('dev', lat=1, relook=2, gate=0.10)
    m.reset(itf.EpisodeInfo(search_area=(-1, 1, -1, 1), duration_s=10.0,
                            rate_hz=10.0, pick_zone=(0.35, 0.56)),
            np.random.default_rng(0))
    m.item = (1.0, 0.0)
    assert m._relook(0.0, None)                    # stops, starts waiting
    assert m._relook(0.6, (3.0, 2.0))              # another item: rejected
    assert m.stats['relook_rejected'] == 1
    assert m._relook(0.7, (1.04, 0.02))            # same item: kept
    assert not m._relook(0.8, (0.98, -0.01))       # two kept: done
    assert m.item == pytest.approx((1.01, 0.005), abs=1e-6)
