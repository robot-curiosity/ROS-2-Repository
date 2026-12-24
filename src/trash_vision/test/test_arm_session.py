"""Tests for tools/arm_session.py on the simulated arm. Skipped without so101_pickup."""
import importlib.util
import json
from pathlib import Path
import threading
import time
import urllib.error
import urllib.request

import pytest

HERE = Path(__file__).resolve()
REPO = HERE.parents[3]
ROOTS = [p for p in (REPO / 'so101_pickup',) if (p / 'config/settings.toml').exists()]
TOOL = REPO / 'tools/arm_session.py'
# A module-level pytest.skip here makes the ROS container's pytest skip EVERY test file.
pytestmark = pytest.mark.skipif(not ROOTS, reason='so101_pickup (PR 88) is not in this checkout')

spec = importlib.util.spec_from_file_location('arm_session', TOOL)
arm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(arm)


@pytest.fixture(scope='module')
def pkg():
    return arm.load_package(ROOTS[0])


@pytest.fixture
def make(pkg, tmp_path):
    import tomllib
    cfg = tomllib.loads((ROOTS[0] / 'config/settings.toml').read_text())
    kin = pkg.kinematics.SO101Kinematics(ROOTS[0] / 'upstream/SO101/so101_new_calib.urdf')

    def build(bus=None, grant=True, block=None, stuck=None):
        cal = arm.sim_calibration(pkg)
        start = cal.q_to_ticks(kin.solve_with_tilt_fallback(arm.READY, wrist_roll=0.0).q)
        start['gripper'] = cal.gripper.to_ticks(0.2)
        ids = {n: i + 1 for i, n in enumerate(pkg.config.JOINT_ORDER)}
        io = pkg.arm_io.SimIO(ids, start, gripper_block_ticks=block, stuck_joint=stuck)
        io.engage()
        s = arm.Session(pkg, io, cal, kin, cfg, bus, tmp_path / 'log.jsonl')
        s.end_at = s.clock() + 600
        if grant:
            s.grant()
        return s
    return build


def test_nothing_moves_before_the_operator_says_ok(make):
    s = make(grant=False)
    out = s.call('move', {'x': 0.2, 'y': 0, 'z': 0.1})
    assert not out['ok'] and 'operator' in out['refused']
    assert s.io.io.log == []


def test_pick_sequence_keeps_squeezing_through_the_lift(make):
    s = make()
    s.io.io.gripper_block = s.cal.gripper.to_ticks(0.35)
    assert s.call('grip', {'opening': 0.9})['ok']
    assert s.call('move', {'x': 0.22, 'y': 0.03, 'z': 0.08})['ok']
    assert s.call('move', {'x': 0.22, 'y': 0.03, 'z': 0.02})['ok']
    g = s.call('grip', {'opening': 0.0})
    assert g['ok'] and g['stalled_on_something']
    n = len(s.io.io.log)
    up = s.call('move', {'x': 0.22, 'y': 0.03, 'z': 0.12})
    assert up['ok'] and abs(up['state']['tcp'][2] - 0.12) < 0.004
    jaw = {c['gripper'] for c in s.io.io.log[n:]}
    assert max(jaw) < s.io.io.gripper_block - 20      # commanded tighter than the object, all the way


def test_empty_jaw_is_reported(make):
    s = make()
    s.call('grip', {'opening': 0.9})
    assert s.call('grip', {'opening': 0.0})['stalled_on_something'] is False


@pytest.mark.parametrize('args,why', [
    ({'x': 0.5, 'y': 0, 'z': 0.1}, 'workspace'),
    ({'x': 0.2, 'y': 0, 'z': -0.3}, 'workspace'),
    ({'x': float('nan'), 'y': 0, 'z': 0.1}, 'workspace'),
    ({'x': 0.27, 'y': 0.1, 'z': 0.02}, 'go up first'),
    ({'x': 'a', 'y': 0, 'z': 0.1}, 'bad argument'),
    ({'x': 0.2, 'y': 0, 'z': 0.1, 'speed': 99}, 'unknown'),
])
def test_bad_moves_are_refused_without_motion(make, args, why):
    s = make()
    out = s.call('move', args)
    assert not out['ok'] and why in out['refused']
    assert s.io.io.log == [] and s.why_not() is None


def test_low_sideways_and_wrist_turns_are_refused(make):
    s = make()
    assert s.call('move', {'x': 0.2, 'y': 0, 'z': 0.03})['ok']
    assert 'go up' in s.call('move', {'x': 0.24, 'y': 0, 'z': 0.03})['refused']
    assert 'go up' in s.call('move', {'x': 0.2, 'y': 0, 'z': 0.03, 'roll_deg': 40})['refused']


def test_operator_stop_halts_a_running_move_and_blocks_until_ok(make):
    s = make()
    out = {}
    t = threading.Thread(target=lambda: out.update(s.call('move', {'x': 0.2, 'y': -0.11, 'z': 0.12})))
    t.start()
    time.sleep(0.6)
    s.stop('operator')
    t.join(2)
    assert 'fault' in out
    where = s.io.io.goal['shoulder_pan']
    time.sleep(0.3)
    assert s.io.io.goal['shoulder_pan'] == where
    assert 'stopped' in s.call('ready', {})['refused']
    s.grant()
    assert s.call('ready', {})['ok']


class Table:
    """Simulated arm that cannot push its tip below a surface."""

    def __init__(self, io, cal, kin, z):
        self.io, self.cal, self.kin, self.z = io, cal, kin, z

    def __getattr__(self, name):
        return getattr(self.io, name)

    def _blocked(self, action):
        before = dict(self.io.pos)
        out = action()
        if self.kin.tcp_position(self.cal.ticks_to_q(self.io.pos))[2] < self.z:
            self.io.pos = before
        return out

    def write_goals(self, goals):
        self._blocked(lambda: self.io.write_goals(goals))

    def read_ticks(self):
        self._blocked(self.io.read_ticks)
        return {n: int(round(v)) for n, v in self.io.pos.items()}

    def hold(self):
        t = self.read_ticks()
        self.write_goals(t)
        return t


def test_it_finds_a_table_below_the_book_by_touch_and_carries_on(make):
    s = make()
    s.io.io = Table(s.io.io, s.cal, s.kin, -0.055)
    assert s.call('move', {'x': 0.24, 'y': 0.0, 'z': 0.07})['ok']
    down = s.call('move', {'x': 0.24, 'y': 0.0, 'z': -0.12})
    assert down['ok'] and 'lags' in down['contact']
    assert abs(down['state']['tcp'][2] + 0.055) < 0.004
    goal = s.kin.tcp_position(s.cal.ticks_to_q({n: s.io.io.goal[n] for n in s.io.names}))
    assert goal[2] > -0.06                                  # it does not keep pushing
    assert s.why_not() is None
    assert s.call('move', {'x': 0.24, 'y': 0.0, 'z': 0.07})['ok']


def test_stall_away_from_the_table_waits_for_the_operator(make):
    s = make(stuck='shoulder_pan')
    out = s.call('move', {'x': 0.2, 'y': 0.11, 'z': 0.12})
    assert 'stalled' in out['fault'] and s.why_not()


def test_unexpected_current_stops_a_low_move(make):
    bus = Bus()
    s = make(bus=bus)
    bus.amps = 80
    assert s.call('ready', {})['ok']
    assert s.call('move', {'x': 0.2, 'y': 0, 'z': 0.03})['ok']
    bus.amps = 200
    assert 'draws 200' in s.call('move', {'x': 0.2, 'y': 0, 'z': -0.02})['contact']
    out = s.call('move', {'x': 0.2, 'y': 0, 'z': 0.03})      # still pressed: may start, is judged a moment later
    assert out['ok'] and s.why_not() is None


def test_grant_and_session_run_out(make):
    s = make()
    s.ok_until = s.clock() - 1
    assert 'type ok' in s.call('ready', {})['refused']
    s.end_at = s.clock() - 1
    s.grant()
    assert 'over' in s.call('ready', {})['refused']


class Bus:
    def __init__(self, temp=30, status=0):
        self.temp, self.status, self.amps = temp, status, 20

    def read(self, _id, _addr, _n):
        return bytes([10, 0, 120, self.temp, 0, self.status, 0, 0, 0, self.amps, 0])


@pytest.mark.parametrize('bus', [Bus(temp=60), Bus(status=0x04), Bus(status=0x20)])
def test_hot_or_faulty_servo_blocks_motion(make, bus):
    s = make(bus=bus)
    out = s.call('ready', {})
    assert 'fault' in out and s.why_not() and s.io.io.log[1:] == []


def test_speed_is_capped(make):
    s = make()
    s.cfg['motion']['max_vel_deg_s'] = min(999, arm.MAX_VEL_DEG_S)
    assert s.call('move', {'x': 0.2, 'y': 0.1, 'z': 0.15})['ok']
    pan = [c['shoulder_pan'] for c in s.io.io.log]
    fastest = max(abs(b - a) for a, b in zip(pan, pan[1:])) * 360 / 4096 * 50
    assert fastest < 1.6 * arm.MAX_VEL_DEG_S


def test_http_needs_the_code_but_stop_does_not(make):
    s = make()
    srv = arm.ThreadingHTTPServer(('127.0.0.1', 0), arm.make_handler(s, '123456'))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = 'http://127.0.0.1:%d' % srv.server_port

    def post(path, body, code=None):
        r = urllib.request.Request(base + path, json.dumps(body).encode(), {'X-Session-Code': code or ''})
        return json.loads(urllib.request.urlopen(r, timeout=20).read())
    with pytest.raises(urllib.error.HTTPError):
        post('/ready', {})
    assert post('/ready', {}, '123456')['ok']
    assert post('/stop', {})['ok']
    assert 'stopped' in post('/ready', {}, '123456')['refused']
    srv.shutdown()


def test_live_is_refused_with_the_gates_as_shipped(pkg):
    assert len(arm.live_problems(ROOTS[0], arm.sim_calibration(pkg))) == 4
    assert any('calibration' in p for p in arm.live_problems(ROOTS[0], None))


def test_unmeasured_joint_zeros_are_allowed_but_slow(pkg, make):
    cal = arm.sim_calibration(pkg)
    cal.joints['elbow_flex'].validated = False
    assert len(arm.live_problems(ROOTS[0], cal)) == 4             # only the operator's own four checks
    s = make()
    assert s.cfg['motion']['max_vel_deg_s'] > arm.LOW_VEL_DEG_S and s.state()['calibrated']
    slow = arm.Session(pkg, s.io.io, cal, s.kin, s.cfg)
    assert slow.cfg['motion']['max_vel_deg_s'] == arm.LOW_VEL_DEG_S
    assert not slow.state()['calibrated'] and not slow.state()['live']


def test_a_single_wild_temperature_does_not_stop_the_arm(make):
    class Wild(Bus):
        n = 0

        def read(self, *a):
            self.n += 1
            self.temp = 74 if self.n % 9 == 0 else 30
            return super().read(*a)
    s = make(Wild())
    assert s.call('move', {'x': 0.2, 'y': 0, 'z': 0.1})['ok']


def test_carry_over_its_head_keeps_the_squeeze_and_comes_back(make):
    s = make()
    s.grip_cmd = 0.1
    assert s.call('grip', {'opening': 0.1})['ok']
    assert s.call('behind', {})['ok']
    assert s.state()['tcp'][0] < -0.2 and abs(s.state()['grip'] - 0.1) < 0.02
    assert s.call('grip', {'opening': 0.7})['ok'] and s.call('ready', {})['ok']
    low = s.call('move', {'x': 0.2, 'y': 0.0, 'z': 0.03})
    assert low['ok'] and 'first' in s.call('behind', {})['refused']
