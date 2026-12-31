"""Tests for the grasp test runner (item 55): limits, lock, batches, log lines."""
import copy
import glob
import json
import os
import re
import subprocess
import sys

import pytest
import yaml

from trash_vision import grasp_log as gl
from trash_vision import grasp_runner as gcli
from trash_vision import grasp_runner_logic as gr

PKG = os.path.join(os.path.dirname(__file__), '..')
ROOT = os.path.abspath(os.path.join(PKG, '..', '..'))
Z = -0.1825


def shipped():
    with open(os.path.join(PKG, 'config', 'robot.yaml')) as f:
        return yaml.safe_load(f)


def live_config():
    """A config with every real value filled in and the unlock set."""
    cfg = shipped()
    run = cfg['grasp_runner']['ros__parameters']
    run.update(live_unlocked=True, camera_source='0', arm_base_height_m=0.2155,
               workspace_x_min_m=0.2, workspace_x_max_m=0.35,
               workspace_y_abs_max_m=0.15, workspace_z_max_m=0.25,
               load_stop=700.0, temp_stop_c=55.0)
    return cfg


class Recording(gr.DryBackend):
    """Dry backend that remembers every command it was given."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.writes = []

    def write(self, pose):
        self.writes.append(list(pose))
        super().write(pose)


class Grabby(Recording):
    """Pretends to be live: the gripper stalls on an object."""

    def __init__(self, first_misses=False):
        super().__init__()
        self.first_misses = first_misses
        self.opened_once = False
        self.closed_once = False
        self.gripper_floor = None if first_misses else 15.0

    def write(self, pose):
        if self.first_misses:
            if pose[-1] >= 49:
                if self.closed_once:
                    self.gripper_floor = 15.0
                self.opened_once = True
            elif pose[-1] <= 0.5 and self.opened_once:
                self.closed_once = True
        super().write(pose)


def make_ctx(tmp_path, backend=None, config=None, camera=None, **kwargs):
    cfg = config or shipped()
    ctx = gr.Context(
        backend or Recording(), camera or gr.DryCamera(),
        gr.build_limits(cfg), gr.ik_config(cfg), str(tmp_path),
        stop_file=str(tmp_path / 'STOP'), **kwargs)
    return ctx


PARAMS = {'clearance_m': 0.06, 'lift_m': 0.12, 'close_settle_s': 0.8,
          'camera_id': None}


def read_lines(path):
    with open(path) as f:
        records, problems = gl.read(f)
    assert problems == []
    return records


# ---------------------------------------------------------------- limits

def test_shipped_yaml_is_locked_and_lists_what_live_needs():
    run = shipped()['grasp_runner']['ros__parameters']
    assert run['live_unlocked'] is False
    limits = gr.build_limits(shipped())
    assert set(limits.unset) == set(gr.UNSET_NAMES)
    assert 'load_stop' in limits.from_fallback


def test_gripper_torque_can_be_lowered_never_raised():
    cfg = shipped()
    cfg['grasp_runner']['ros__parameters']['gripper_torque_fraction'] = 0.9
    assert gr.build_limits(cfg).gripper_torque == 0.5
    cfg['grasp_runner']['ros__parameters']['gripper_torque_fraction'] = 0.3
    assert gr.build_limits(cfg).gripper_torque == 0.3


def test_speed_is_the_lower_of_arm_and_runner():
    cfg = shipped()
    cfg['arm']['ros__parameters']['max_speed'] = 10.0
    assert gr.build_limits(cfg).max_speed == 10.0
    cfg['arm']['ros__parameters']['max_speed'] = 90.0
    assert gr.build_limits(cfg).max_speed == 20.0


def test_workspace_box_sits_above_the_table():
    limits = gr.build_limits(live_config())
    x0, x1, y0, y1, z0, z1 = limits.box
    assert z0 == pytest.approx(-0.2155 + 0.01)
    assert z1 == pytest.approx(0.0345)
    assert gr.box_problem([0.25, 0.0, Z], limits.box) is None
    assert 'z' in gr.box_problem([0.25, 0.0, -0.2155], limits.box)
    assert 'x' in gr.box_problem([0.5, 0.0, Z], limits.box)
    assert 'y' in gr.box_problem([0.25, 0.4, Z], limits.box)
    assert gr.box_problem([0.25, float('nan'), Z], limits.box)
    assert gr.box_problem([0.25, 0.0], limits.box)


def test_empty_box_is_refused():
    cfg = live_config()
    cfg['grasp_runner']['ros__parameters']['workspace_x_min_m'] = 0.5
    with pytest.raises(gr.RunnerError):
        gr.build_limits(cfg)


# ---------------------------------------------------------------- moves

def test_move_outside_box_writes_nothing(tmp_path):
    ctx = make_ctx(tmp_path)
    with pytest.raises(gr.RunnerError, match='outside workspace'):
        gr.move_to_xyz(ctx, [0.9, 0.0, Z])
    with pytest.raises(gr.RunnerError, match='outside workspace'):
        gr.move_to_xyz(ctx, [0.25, 0.0, -0.3])
    assert ctx.backend.writes == []


def test_unreachable_point_is_refused(tmp_path):
    ctx = make_ctx(tmp_path)
    with pytest.raises(gr.RunnerError, match='not reachable'):
        gr.move_to_xyz(ctx, [0.29, 0.25, Z])
    assert ctx.backend.writes == []


def test_joint_limits_refuse_before_anything_moves(tmp_path):
    cfg = shipped()
    cfg['arm']['ros__parameters']['joint_max'] = [1.0, 1.0, 1.0, 1.0, 1.0, 100.0]
    cfg['arm']['ros__parameters']['joint_min'] = [-1.0] * 5 + [-10.0]
    ctx = make_ctx(tmp_path, config=cfg)
    with pytest.raises(gr.RunnerError, match='refused'):
        gr.move_to_xyz(ctx, [0.25, 0.0, Z])
    assert ctx.backend.writes == []


def test_a_good_move_arrives_and_leaves_stow_via_hover(tmp_path):
    ctx = make_ctx(tmp_path)
    pose = gr.move_to_xyz(ctx, [0.25, 0.02, Z])
    assert ctx.backend.read()[:-1] == pytest.approx(pose[:-1])
    hover = ctx.limits.hover
    assert any(w[1] == pytest.approx(hover[1]) and w[2] == pytest.approx(hover[2])
               for w in ctx.backend.writes)


def test_gripper_command_is_kept_while_the_jaws_are_stalled(tmp_path):
    backend = Recording()
    backend.gripper_floor = 15.0          # holding an object
    ctx = make_ctx(tmp_path, backend=backend)
    gr.move_to_xyz(ctx, [0.26, 0.0, Z + 0.06], 50.0)
    gr.move_gripper(ctx, 0.0)
    assert backend.read()[-1] == 15.0     # measured: stalled
    before = len(backend.writes)
    gr.move_to_xyz(ctx, [0.26, 0.0, Z + 0.12])
    gr.move_to_pose(ctx, list(ctx.limits.stow[:-1]) + [ctx.commanded[-1]])
    assert len(backend.writes) > before
    assert {w[-1] for w in backend.writes[before:]} == {0.0}


def test_gripper_outside_open_closed_is_refused(tmp_path):
    ctx = make_ctx(tmp_path)
    with pytest.raises(gr.RunnerError):
        gr.move_gripper(ctx, 110.0)
    with pytest.raises(gr.RunnerError):
        gr.move_gripper(ctx, -5.0)
    assert ctx.backend.writes == []


def test_speed_never_exceeds_the_limit(tmp_path):
    ctx = make_ctx(tmp_path)
    gr.move_to_xyz(ctx, [0.25, 0.0, Z])
    w = ctx.backend.writes
    biggest = max(max(abs(a - b) for a, b in zip(p[:-1], q[:-1]))
                  for p, q in zip(w, w[1:]))
    assert biggest <= ctx.limits.max_speed * ctx.limits.period + 1e-6


# --------------------------------------------------------------- stops

def test_stop_file_stops_the_move(tmp_path):
    ctx = make_ctx(tmp_path)
    (tmp_path / 'STOP').write_text('')
    with pytest.raises(gr.Stop) as info:
        gr.move_to_xyz(ctx, [0.25, 0.0, Z])
    assert info.value.failure == 'stopped_by_human'
    assert ctx.backend.writes == []


def test_ctrl_c_flag_stops_the_move(tmp_path):
    ctx = make_ctx(tmp_path, interrupted=lambda: True)
    with pytest.raises(gr.Stop) as info:
        gr.move_to_xyz(ctx, [0.25, 0.0, Z])
    assert info.value.failure == 'stopped_by_human'


def test_load_and_temperature_stops(tmp_path):
    backend = Recording()
    backend.load = 900.0
    with pytest.raises(gr.Stop) as info:
        gr.move_to_xyz(make_ctx(tmp_path, backend=backend), [0.25, 0.0, Z])
    assert info.value.failure == 'overload'
    backend = Recording()
    backend.load = -900.0                 # the sign is only a direction
    with pytest.raises(gr.Stop) as info:
        gr.move_to_xyz(make_ctx(tmp_path, backend=backend), [0.25, 0.0, Z])
    assert info.value.failure == 'overload'
    backend = Recording()
    backend.temp_c = 80.0
    with pytest.raises(gr.Stop) as info:
        gr.move_to_xyz(make_ctx(tmp_path, backend=backend), [0.25, 0.0, Z])
    assert info.value.failure == 'overheat'


def test_a_move_that_never_arrives_times_out(tmp_path):
    class Stuck(Recording):
        def write(self, pose):
            self.writes.append(list(pose))      # the arm does not move

    ctx = make_ctx(tmp_path, backend=Stuck())
    with pytest.raises(gr.Stop) as info:
        gr.move_to_xyz(ctx, [0.25, 0.0, Z])
    assert info.value.failure == 'timeout'


def test_safe_stop_stows_even_with_the_stop_file_and_keeps_the_grip(tmp_path):
    ctx = make_ctx(tmp_path)
    gr.move_to_xyz(ctx, [0.26, 0.0, Z + 0.06], 50.0)
    gr.move_gripper(ctx, 0.0)
    (tmp_path / 'STOP').write_text('')
    assert gr.safe_stop(ctx) == 'safe stop: stowed'
    assert ctx.backend.read()[:-1] == pytest.approx(ctx.limits.stow[:-1])
    assert ctx.backend.read()[-1] == 0.0
    with pytest.raises(gr.Stop):          # checks are back on afterwards
        gr.move_to_xyz(ctx, [0.25, 0.0, Z])


def test_safe_stop_says_so_when_it_cannot_stow(tmp_path):
    class Stuck(Recording):
        def write(self, pose):
            self.writes.append(list(pose))

    ctx = make_ctx(tmp_path, backend=Stuck())
    ctx.backend.pose = [10.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    ctx.commanded = list(ctx.backend.pose)
    assert 'hold the arm' in gr.safe_stop(ctx)


def test_camera_lost_is_a_stop(tmp_path):
    camera = gr.DryCamera()
    camera.fail = True
    ctx = make_ctx(tmp_path, camera=camera)
    with pytest.raises(gr.Stop, match='camera lost'):
        gr.take_photo(ctx, 'x')


# ----------------------------------------------------------- live gate

def gate(cfg, live=True, backend='lerobot', tty=True, typed=gr.CONFIRM_PHRASE):
    return gr.live_gate(cfg, live, backend, tty, lambda prompt: typed)


def test_live_needs_every_gate():
    assert gate(live_config())[0] is True
    cfg = live_config()
    cfg['grasp_runner']['ros__parameters']['live_unlocked'] = False
    assert 'live_unlocked' in gate(cfg)[1]
    cfg['grasp_runner']['ros__parameters']['live_unlocked'] = 'true'
    assert gate(cfg)[0] is False          # only a real true counts
    assert 'needs --live' in gate(live_config(), live=False)[1]
    assert 'terminal' in gate(live_config(), tty=False)[1]
    assert 'not typed' in gate(live_config(), typed='yes')[1]
    assert gate(live_config(), backend='dry')[0] is False


def test_live_refuses_while_a_limit_is_unset():
    cfg = live_config()
    cfg['grasp_runner']['ros__parameters']['load_stop'] = 0.0
    ok, message = gate(cfg)
    assert not ok and 'load_stop' in message and 'TODO' in message
    cfg = live_config()
    cfg['grasp_runner']['ros__parameters']['camera_source'] = ''
    assert 'camera_source' in gate(cfg)[1]


def test_nothing_in_the_code_can_set_the_unlock():
    sources = ''
    for name in ('grasp_runner.py', 'grasp_runner_logic.py'):
        with open(os.path.join(PKG, 'trash_vision', name)) as f:
            sources += f.read()
    assert not re.search(r"live_unlocked'?\]?\s*[:=]\s*True", sources)
    assert 'safe_dump' not in sources and 'yaml.dump' not in sources
    assert '--unlock' not in sources
    parser = gcli.build_parser()
    assert all('unlock' not in a for act in parser._actions
               for a in act.option_strings)


def test_live_backend_cannot_be_reached_while_locked(tmp_path):
    args = gcli.build_parser().parse_args(
        ['--backend', 'lerobot', '--live', 'status'])
    sys.modules.pop('lerobot', None)
    with pytest.raises(gr.RunnerError, match='live_unlocked'):
        gcli.make_context(args, shipped(), tty=True, ask=lambda p: 'MOVE THE ARM')
    assert 'lerobot' not in sys.modules
    assert 'trash_vision.arm_node' not in sys.modules
    args = gcli.build_parser().parse_args(['--live', 'status'])
    with pytest.raises(gr.RunnerError, match='--backend lerobot'):
        gcli.make_context(args, shipped())


def test_dry_run_imports_nothing_that_opens_hardware():
    code = (
        "import sys, json\n"
        "sys.path.insert(0, %r)\n"
        "from trash_vision import grasp_runner as g\n"
        "rc = g.main(['--out', %r, 'status'])\n"
        "bad = [m for m in ('lerobot', 'serial', 'rclpy', 'cv2', "
        "'trash_vision.arm_node') if m in sys.modules]\n"
        "print('BAD', bad)\n"
    ) % (os.path.abspath(PKG), os.path.join(ROOT, 'does-not-exist'))
    out = subprocess.run([sys.executable, '-c', code], capture_output=True,
                         text=True, timeout=60)
    assert 'BAD []' in out.stdout, out.stdout + out.stderr
    assert not os.path.exists(os.path.join(ROOT, 'does-not-exist'))


# ------------------------------------------------------ servo wrappers

class FakeBus:
    def __init__(self, fail=False, readback=500):
        self.fail, self.readback, self.written = fail, readback, []

    def sync_read(self, register, normalize=True):
        if self.fail:
            raise RuntimeError('no such register')
        assert normalize is False
        return {'a': {'Present_Load': -120, 'Present_Temperature': 41,
                      'Present_Voltage': 121}[register],
                'b': {'Present_Load': 80, 'Present_Temperature': 45,
                      'Present_Voltage': 119}[register]}

    def write(self, register, motor, value):
        self.written.append((register, motor, value))

    def read(self, register, motor, normalize=True):
        return self.readback


class FakeInner:
    def __init__(self, bus):
        class Robot:
            pass
        self._robot = Robot()
        self._robot.bus = bus

    def read(self):
        return [0.0] * 6

    def write(self, pose):
        pass

    def close(self):
        pass


def test_lerobot_wrapper_reports_worst_case_telemetry():
    arm = gr.LeRobotArm(FakeInner(FakeBus()))
    assert arm.telemetry() == {'load': 120.0, 'temp_c': 45.0,
                               'voltage_v': pytest.approx(11.9)}
    broken = gr.LeRobotArm(FakeInner(FakeBus(fail=True)))
    assert broken.telemetry() == {'load': None, 'temp_c': None,
                                  'voltage_v': None}


def test_gripper_torque_limit_is_set_and_read_back():
    bus = FakeBus()
    gr.LeRobotArm(FakeInner(bus)).set_gripper_torque(0.5)
    assert bus.written == [('Torque_Limit', 'gripper', 500)]
    with pytest.raises(gr.RunnerError, match='reads back'):
        gr.LeRobotArm(FakeInner(FakeBus(readback=1000))).set_gripper_torque(0.5)


# --------------------------------------------------------------- plans

def plan_for(kind, **extra):
    base = {'type': kind}
    spot = [0.26, 0.0, Z]
    if kind in ('reach_map', 'object_fit'):
        base['points' if kind == 'reach_map' else 'spots'] = [spot, spot]
    elif kind == 'pick_reset':
        base['spots'] = [[0.24, -0.08, Z], [0.26, 0.0, Z], [0.24, 0.08, Z]]
        base['trials'] = 4
    else:
        base['spot'] = spot
        base['repeats'] = 1 if kind == 'aim_error' else 3
    base.update(extra)
    return base


def test_parse_plan_expands_every_type():
    for kind in gr.BATCH_TYPES:
        specs, meta, errors = gr.parse_plan(plan_for(kind))
        assert errors == [] and specs, kind
        assert [s['trial_id'] for s in specs] == [
            '%04d' % n for n in range(1, len(specs) + 1)]
    specs, _, _ = gr.parse_plan(plan_for('pick_reset'))
    assert [s['xyz'][1] for s in specs] == [-0.08, 0.0, 0.08, -0.08]
    assert [s['place_xyz'][1] for s in specs] == [0.0, 0.08, -0.08, 0.0]


def test_aim_errors_are_0_5_10_20_30_mm():
    specs, _, errors = gr.parse_plan(plan_for('aim_error'))
    assert errors == []
    assert [s['error_mm'] for s in specs] == [0.0, 5.0, 10.0, 20.0, 30.0]
    assert [s['est_xyz'][1] for s in specs] == pytest.approx(
        [0.0, 0.005, 0.01, 0.02, 0.03])
    specs, _, _ = gr.parse_plan(plan_for('aim_error', direction='x', repeats=2))
    assert len(specs) == 10
    assert specs[2]['est_xyz'][0] == pytest.approx(0.265)
    _, _, errors = gr.parse_plan(plan_for('aim_error', errors_mm=[7]))
    assert errors


def test_more_than_20_trials_is_refused_not_cut():
    for kind, extra in (('reach_map', {'points': [[0.26, 0.0, Z]] * 21}),
                        ('grip_hold', {'repeats': 21}),
                        ('aim_error', {'repeats': 5})):
        _, _, errors = gr.parse_plan(plan_for(kind, **extra))
        assert errors, kind
    specs, _, errors = gr.parse_plan(plan_for('repeatability', repeats=20))
    assert errors == [] and len(specs) == 20


def test_bad_plans_are_listed_with_reasons():
    assert gr.parse_plan([])[2]
    assert gr.parse_plan({'type': 'dance'})[2]
    assert gr.parse_plan({'type': 'reach_map'})[2]
    assert gr.parse_plan(plan_for('reach_map', points=[[1, 2]]))[2]
    assert gr.parse_plan(plan_for('grip_hold', hold_s=1.0))[2]
    assert gr.parse_plan(plan_for('grip_hold', hold_s=99))[2]
    assert gr.parse_plan(plan_for('grip_hold', max_attempts=9))[2]
    assert gr.parse_plan(plan_for('pick_reset', spots=[[0.2, 0, Z]]))[2]


def test_a_plan_cannot_loosen_a_limit(tmp_path):
    plan = plan_for('grip_hold', max_speed=500, workspace_z_max_m=9,
                    gripper_torque_fraction=1.0, load_stop=9999)
    ctx = make_ctx(tmp_path)
    before = (ctx.limits.max_speed, ctx.limits.box, ctx.limits.gripper_torque,
              ctx.limits.load_stop)
    gr.run_batch(ctx, plan, 'dry_run', PARAMS)
    assert before == (ctx.limits.max_speed, ctx.limits.box,
                      ctx.limits.gripper_torque, ctx.limits.load_stop)


def test_example_plans_exist_for_every_type_and_run_dry(tmp_path):
    names = set()
    for path in glob.glob(os.path.join(ROOT, 'docs', 'grasp_plans', '*.json')):
        with open(path) as f:
            plan = json.load(f)
        names.add(plan['type'])
        assert os.path.basename(path) == plan['type'] + '.json'
        ctx = make_ctx(tmp_path / plan['type'])
        summary = gr.run_batch(ctx, plan, 'dry_run', PARAMS)
        assert summary['aborted'] is None
        assert summary['refused'] == 0, plan['type']
        assert summary['dry_run_ok'] == summary['trials_planned']
    assert names == set(gr.BATCH_TYPES)


# ---------------------------------------------------------- dry batches

def test_every_batch_type_in_dry_run_writes_valid_dry_lines(tmp_path):
    for kind in gr.BATCH_TYPES:
        ctx = make_ctx(tmp_path / kind)
        summary = gr.run_batch(ctx, plan_for(kind), 'dry_run', PARAMS)
        records = read_lines(summary['file'])
        assert len(records) == summary['trials_planned'], kind
        for r in records:
            assert r['source'] == 'dry_run'
            assert r['result']['success'] is False
            assert r['result']['failure'] == 'dry_run'
            assert r['result']['attempted'] is False
            assert r['result']['duration_s'] is None
            assert r['files']['photo_before'] is None
        assert summary['success'] is None
        assert gl.summary(records)['trials'] == 0     # dry runs are left out


def test_dry_run_checks_the_plan_without_a_clock_and_without_hardware(tmp_path):
    ctx = make_ctx(tmp_path)
    gr.run_batch(ctx, plan_for('pick_reset'), 'dry_run', PARAMS)
    assert ctx.clock.now() > 0            # virtual time, nothing slept
    assert not ctx.backend.live and not ctx.camera.live


def test_unreachable_spot_is_logged_and_the_batch_goes_on(tmp_path):
    plan = plan_for('grip_hold')
    plan['spot'] = [0.44, 0.0, Z]
    ctx = make_ctx(tmp_path)
    summary = gr.run_batch(ctx, plan, 'dry_run', PARAMS)
    records = read_lines(summary['file'])
    assert len(records) == 3
    assert {r['result']['failure'] for r in records} == {'unreachable'}
    assert all(r['result']['attempted'] is False for r in records)
    assert summary['refused'] == 3


def test_a_refused_plan_runs_nothing(tmp_path):
    ctx = make_ctx(tmp_path)
    with pytest.raises(gr.RunnerError, match='at most 20'):
        gr.run_batch(ctx, plan_for('reach_map', points=[[0.26, 0.0, Z]] * 21),
                     'dry_run', PARAMS)
    assert ctx.backend.writes == []
    assert not os.path.exists(tmp_path / 'trials.jsonl')


# -------------------------------------------------- simulated live batches

def real_ctx(tmp_path, backend):
    return make_ctx(tmp_path, backend=backend, camera=gr.DryCamera())


def test_pick_reset_succeeds_and_every_line_validates(tmp_path):
    ctx = real_ctx(tmp_path, Grabby())
    summary = gr.run_batch(ctx, plan_for('pick_reset'), 'real', PARAMS)
    records = read_lines(summary['file'])
    assert len(records) == 4
    for r in records:
        assert r['source'] == 'real'
        assert r['result']['success'] is True
        assert r['result']['max_rise_m'] >= gl.LIFT_GOAL_M
        assert r['result']['hold_s'] >= gl.HOLD_GOAL_S
        assert r['setup']['gripper_torque_fraction'] == 0.5
        assert os.path.exists(r['files']['samples'])
    assert summary['first_try_success'] == 4
    assert summary['with_retries_success'] == 4
    assert [r['object']['true_xyz_m'][1] for r in records] == [
        -0.08, 0.0, 0.08, -0.08]


def test_first_try_and_with_retries_are_counted_apart(tmp_path):
    backend = Grabby(first_misses=True)
    ctx = real_ctx(tmp_path, backend)
    plan = plan_for('grip_hold', repeats=1, max_attempts=2, hold_s=3.0)
    summary = gr.run_batch(ctx, plan, 'real', PARAMS)
    records = read_lines(summary['file'])
    assert [(r['attempt'], r['result']['failure']) for r in records] == [
        (1, 'missed'), (2, None)]
    assert summary['first_try_success'] == 0
    assert summary['with_retries_success'] == 1
    assert records[1]['result']['hold_s'] >= 3.0


def test_an_empty_gripper_is_a_miss_and_no_retry_is_made_by_default(tmp_path):
    ctx = real_ctx(tmp_path, Recording())      # nothing stalls the jaws
    summary = gr.run_batch(ctx, plan_for('grip_hold', repeats=2), 'real',
                           PARAMS)
    records = read_lines(summary['file'])
    assert [r['result']['failure'] for r in records] == ['missed', 'missed']
    assert summary['first_try_success'] == 0


def test_a_grip_that_lets_go_is_slipped(tmp_path):
    class Slips(Grabby):
        """Holds for two seconds after the close, then the object drops."""

        def __init__(self):
            super().__init__()
            self.clock = None
            self.t_close = None
            self.opened_once = False

        def write(self, pose):
            if pose[-1] >= 49:
                self.opened_once = True
            elif (pose[-1] <= 0.5 and self.opened_once
                    and self.t_close is None):
                self.t_close = self.clock.now()
            super().write(pose)

        def read(self):
            pose = super().read()
            if (self.t_close is not None
                    and self.clock.now() - self.t_close > 2.0):
                pose[-1] = 0.0
            return pose

    backend = Slips()
    ctx = real_ctx(tmp_path, backend)
    backend.clock = ctx.clock
    summary = gr.run_batch(ctx, plan_for('grip_hold', repeats=1, hold_s=10.0),
                           'real', PARAMS)
    records = read_lines(summary['file'])
    assert records[0]['result']['failure'] == 'slipped'
    assert records[0]['result']['success'] is False
    assert records[0]['result']['hold_s'] < 10.0
    assert summary['first_try_success'] == 0


def test_aim_error_batch_logs_the_offsets(tmp_path):
    ctx = real_ctx(tmp_path, Grabby())
    summary = gr.run_batch(ctx, plan_for('aim_error'), 'real', PARAMS)
    records = read_lines(summary['file'])
    assert [r['estimate']['error_sigma_m'] for r in records] == pytest.approx(
        [0.0, 0.005, 0.01, 0.02, 0.03])
    assert all(r['estimate']['error_model'] == 'per_trial' for r in records)
    assert records[3]['command']['grasp_xyz_m'][1] == pytest.approx(0.02)
    assert records[3]['object']['true_xyz_m'][1] == 0.0


def test_measurement_batches_are_not_counted_as_picks(tmp_path):
    for kind in ('reach_map', 'object_fit', 'repeatability'):
        ctx = real_ctx(tmp_path / kind, Grabby())
        summary = gr.run_batch(ctx, plan_for(kind), 'real', PARAMS)
        records = read_lines(summary['file'])
        assert summary['measurements_completed'] == len(records), kind
        assert 'first_try_success' not in summary
        assert all(r['result']['success'] is False for r in records)
        assert all('no lift' in r['notes'] for r in records)


def test_safety_stop_ends_the_batch_after_a_safe_stop(tmp_path):
    class Overloads(Grabby):
        def __init__(self):
            super().__init__()
            self.calls = 0

        def telemetry(self):
            self.calls += 1
            self.load = 900.0 if self.calls > 300 else 100.0
            return super().telemetry()

    backend = Overloads()
    ctx = real_ctx(tmp_path, backend)
    summary = gr.run_batch(ctx, plan_for('pick_reset', trials=6), 'real',
                           PARAMS)
    records = read_lines(summary['file'])
    assert summary['aborted'].startswith('servo load')
    assert 1 <= len(records) < 6
    assert records[-1]['result']['failure'] == 'overload'
    assert summary['safe_stop'] == 'safe stop: stowed'
    assert summary['first_try_success'] == len(records) - 1


def test_stop_file_during_a_batch_is_stopped_by_human(tmp_path):
    ctx = real_ctx(tmp_path, Grabby())
    (tmp_path / 'STOP').write_text('')
    summary = gr.run_batch(ctx, plan_for('pick_reset'), 'real', PARAMS)
    records = read_lines(summary['file'])
    assert len(records) == 1
    assert records[0]['result']['failure'] == 'stopped_by_human'
    assert summary['safe_stop'] == 'safe stop: stowed'


def test_camera_lost_ends_the_batch(tmp_path):
    camera = gr.DryCamera()
    camera.fail = True
    ctx = make_ctx(tmp_path, backend=Grabby(), camera=camera)
    summary = gr.run_batch(ctx, plan_for('pick_reset'), 'real', PARAMS)
    assert summary['aborted'] == 'camera lost'
    assert summary['attempts_logged'] == 1


def test_photos_are_taken_before_and_after_and_samples_are_written(tmp_path):
    camera = gr.DryCamera()
    ctx = make_ctx(tmp_path, backend=Grabby(), camera=camera)
    summary = gr.run_batch(ctx, plan_for('object_fit'), 'real', PARAMS)
    assert len(camera.requested) == 4
    assert camera.requested[0].endswith('trial0001_a1_before.jpg')
    assert camera.requested[1].endswith('trial0001_a1_after.jpg')
    records = read_lines(summary['file'])
    with open(records[0]['files']['samples']) as f:
        rows = f.read().splitlines()
    assert rows[0] == ','.join(gr.SAMPLE_COLUMNS)
    assert len(rows) > 5
    assert all(len(r.split(',')) == len(gr.SAMPLE_COLUMNS) for r in rows)


# ------------------------------------------------------------------ CLI

def run_cli(capsys, tmp_path, *argv):
    code = gcli.main(['--out', str(tmp_path)] + list(argv))
    return code, json.loads(capsys.readouterr().out)


def test_cli_status_is_json_and_dry(tmp_path, capsys):
    code, out = run_cli(capsys, tmp_path, 'status')
    assert code == 0 and out['ok'] and out['mode'] == 'dry_run'
    assert out['live_unlocked'] is False
    assert len(out['pose']) == 6
    assert 'load_stop' in out['unset_for_live']


def test_cli_moves_in_dry_run_and_refuses_outside_the_box(tmp_path, capsys):
    code, out = run_cli(capsys, tmp_path, 'move_to', '0.25', '0.0', str(Z))
    assert code == 0 and len(out['pose']) == 6
    code, out = run_cli(capsys, tmp_path, 'move_to', '0.9', '0', str(Z))
    assert code == 1 and 'outside workspace' in out['error']
    for name in ('open', 'close', 'stow'):
        code, out = run_cli(capsys, tmp_path, name)
        assert code == 0 and out['command'] == name


def test_cli_photo_in_dry_run_saves_nothing(tmp_path, capsys):
    code, out = run_cli(capsys, tmp_path, 'photo')
    assert code == 0 and out['saved'] is None
    assert not os.path.exists(tmp_path / 'photos')


def test_cli_batch_writes_valid_lines(tmp_path, capsys):
    plan = tmp_path / 'plan.json'
    plan.write_text(json.dumps(plan_for('aim_error')))
    code, out = run_cli(capsys, tmp_path, 'batch', str(plan))
    assert code == 0 and out['mode'] == 'dry_run'
    assert out['dry_run_ok'] == 5
    assert gl.main([out['file']]) == 0


def test_cli_bad_plan_and_missing_file_are_json_errors(tmp_path, capsys):
    plan = tmp_path / 'plan.json'
    plan.write_text(json.dumps({'type': 'dance'}))
    code, out = run_cli(capsys, tmp_path, 'batch', str(plan))
    assert code == 1 and 'plan refused' in out['error']
    code, out = run_cli(capsys, tmp_path, 'batch', str(tmp_path / 'nope.json'))
    assert code == 1 and out['error']


def test_cli_lerobot_backend_is_refused_while_locked(tmp_path, capsys):
    code = gcli.main(['--out', str(tmp_path), '--backend', 'lerobot',
                      '--live', 'status'], ask=lambda p: 'MOVE THE ARM',
                     tty=True)
    out = json.loads(capsys.readouterr().out)
    assert code == 1 and 'live_unlocked' in out['error']


def test_cli_stop_file_gives_a_safe_stop_result(tmp_path, capsys):
    (tmp_path / 'STOP').write_text('')
    cfg = copy.deepcopy(shipped())
    cfg['grasp_runner']['ros__parameters']['stop_file'] = str(tmp_path / 'STOP')
    cfg_path = tmp_path / 'robot.yaml'
    cfg_path.write_text(yaml.safe_dump(cfg))
    code = gcli.main(['--config', str(cfg_path), '--out', str(tmp_path),
                      'move_to', '0.25', '0', str(Z)])
    out = json.loads(capsys.readouterr().out)
    assert code == 1 and out['failure'] == 'stopped_by_human'
    assert out['safe_stop'] == 'safe stop: stowed'
