"""Grasp test runner: ros2 run trash_vision grasp_runner <command> ...

Commands: status, move_to X Y Z, open, close, stow, photo, batch PLAN.json.
Coordinates are metres in the arm base frame of docs/GRASP_LOG_FORMAT.md.
Output is one JSON object on stdout, so a person or an AI agent can drive it.

DRY RUN BY DEFAULT: the dry backend never imports LeRobot or opens a serial
port. Going live needs ``grasp_runner.live_unlocked: true`` in robot.yaml
(only Bryan or Christopher set it), ``--backend lerobot --live`` and the
phrase typed at a terminal. Create the stop file (``stop_file`` in
robot.yaml) or press Ctrl-C for a safe stop.
"""
import argparse
import json
import os
import signal
import sys
import time

import yaml

from trash_vision import config_logic as cl
from trash_vision import grasp_runner_logic as gr
from trash_vision.hardware_check import default_config_path

COMMANDS = ('status', 'move_to', 'open', 'close', 'stow', 'photo', 'batch')


def load_config(path):
    """Return the parsed robot.yaml."""
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def build_parser():
    """Return the argument parser."""
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--config', default=None, help='robot.yaml to read')
    p.add_argument('--backend', choices=('dry', 'lerobot'), default='dry')
    p.add_argument('--live', action='store_true',
                   help='needed with --backend lerobot')
    p.add_argument('--out', default=None,
                   help='output folder (default grasp_runner.output_dir)')
    sub = p.add_subparsers(dest='command', required=True)
    sub.add_parser('status')
    mv = sub.add_parser('move_to')
    for axis in 'xyz':
        mv.add_argument(axis, type=float)
    for name in ('open', 'close', 'stow', 'photo'):
        sub.add_parser(name)
    b = sub.add_parser('batch')
    b.add_argument('plan', help='plan JSON file (see docs/BRINGUP.md)')
    return p


def _out_dir(args, run):
    base = args.out or run.get('output_dir') or '~/curiosity_trials/grasp'
    return os.path.expanduser(base)


def make_context(args, config, tty=None, ask=input, interrupted=None):
    """Return (Context, source). Raises RunnerError if the gates fail."""
    run = cl.node_params(config, 'grasp_runner')
    limits = gr.build_limits(config)
    out_dir = _out_dir(args, run)
    stop_file = os.path.expanduser(
        run.get('stop_file') or os.path.join(out_dir, 'STOP'))
    sample_period = float(run.get('sample_period_s', 0.1))
    ik = gr.ik_config(config)
    if args.backend == 'dry':
        if args.live:
            raise gr.RunnerError('--live needs --backend lerobot')
        return gr.Context(
            gr.DryBackend(), gr.DryCamera(), limits, ik, out_dir,
            stop_file=stop_file, interrupted=interrupted,
            sample_period_s=sample_period), 'dry_run'
    tty = sys.stdin.isatty() if tty is None else tty
    ok, message = gr.live_gate(config, args.live, args.backend, tty, ask)
    if not ok:
        raise gr.RunnerError(message)
    # Only now is anything imported or opened.
    from trash_vision.arm_node import LeRobotBackend
    arm = cl.node_params(config, 'arm')
    backend = gr.LeRobotArm(LeRobotBackend(
        arm['port'], arm.get('robot_id', 'curiosity_follower'),
        bool(arm.get('use_degrees', True))))
    try:
        backend.set_gripper_torque(limits.gripper_torque)
        tele = backend.telemetry()
        if tele['load'] is None or tele['temp_c'] is None:
            raise gr.RunnerError(
                'refused: the servos do not report load and temperature, '
                'so the load and temperature stops cannot work')
        camera = gr.CvCamera(run['camera_source'])
    except Exception:
        backend.close()
        raise
    return gr.Context(
        backend, camera, limits, ik, out_dir, clock=_RealClock(),
        stop_file=stop_file, interrupted=interrupted,
        sample_period_s=sample_period), 'real'


class _RealClock:
    @staticmethod
    def now():
        return time.monotonic()

    @staticmethod
    def sleep(seconds):
        time.sleep(max(0.0, seconds))


def status(ctx, source, config):
    """Return the status dict (read only)."""
    lim = ctx.limits
    run = cl.node_params(config, 'grasp_runner')
    return {
        'ok': True, 'command': 'status', 'mode': source,
        'backend': ctx.backend.name,
        'live_unlocked': run.get('live_unlocked') is True,
        'pose': ctx.backend.read(), 'joints': gr.al.JOINT_NAMES,
        'telemetry': ctx.backend.telemetry(),
        'stop_file': ctx.stop_file,
        'stop_file_present': os.path.exists(ctx.stop_file),
        'workspace_box_xxyyzz_m': list(lim.box),
        'joint_limits': [list(p) for p in lim.joint_limits],
        'max_speed': lim.max_speed, 'gripper_torque': lim.gripper_torque,
        'load_stop': lim.load_stop, 'temp_stop_c': lim.temp_stop_c,
        'move_timeout_s': lim.move_timeout_s,
        'unset_for_live': lim.unset,
        'dry_run_fallbacks_used': lim.from_fallback}


def run_command(ctx, source, config, args):
    """Run one command and return its result dict."""
    cmd = args.command
    if cmd == 'status':
        return status(ctx, source, config)
    if cmd == 'photo':
        run = cl.node_params(config, 'grasp_runner')
        name = time.strftime('photo_%Y%m%d_%H%M%S')
        path = gr.take_photo(ctx, name)
        return {'ok': True, 'command': cmd, 'mode': source, 'saved': path,
                'note': None if path else 'dry run: no camera opened',
                'camera_configured': not cl.is_unset(
                    run.get('camera_source'))}
    if cmd == 'move_to':
        pose = gr.move_to_xyz(ctx, [args.x, args.y, args.z])
        return {'ok': True, 'command': cmd, 'mode': source,
                'xyz_m': [args.x, args.y, args.z], 'pose': pose}
    if cmd == 'open':
        gr.move_gripper(ctx, ctx.limits.gripper_open)
    elif cmd == 'close':
        gr.move_gripper(ctx, ctx.limits.gripper_closed)
    elif cmd == 'stow':
        gr.move_to_pose(ctx, list(ctx.limits.stow[:-1])
                        + [ctx.commanded[-1]])
    elif cmd == 'batch':
        with open(args.plan, encoding='utf-8') as f:
            plan = json.load(f)
        run = cl.node_params(config, 'grasp_runner')
        params = {
            'clearance_m': float(run.get('clearance_m', 0.06)),
            'lift_m': float(run.get('lift_m', 0.12)),
            'close_settle_s': float(run.get('close_settle_s', 0.8)),
            'camera_id': None}
        summary = gr.run_batch(ctx, plan, source, params)
        summary.update({'ok': summary['aborted'] is None,
                        'command': cmd})
        return summary
    return {'ok': True, 'command': cmd, 'mode': source,
            'pose': ctx.backend.read()}


def main(argv=None, ask=input, tty=None):
    """Entry point; returns 0 for ok, 1 for refused or stopped, 2 usage."""
    args = build_parser().parse_args(argv)
    config = load_config(args.config or default_config_path())
    flag = {'hit': False}

    def on_sigint(signum, frame):
        flag['hit'] = True

    old = signal.signal(signal.SIGINT, on_sigint)
    ctx = None
    result = {}
    try:
        ctx, source = make_context(args, config, tty=tty, ask=ask,
                                   interrupted=lambda: flag['hit'])
        result = run_command(ctx, source, config, args)
        code = 0 if result.get('ok') else 1
    except gr.Stop as exc:
        result = {'ok': False, 'command': args.command, 'stopped': exc.reason,
                  'failure': exc.failure, 'safe_stop': gr.safe_stop(ctx)}
        code = 1
        ctx.exit_stowed = True
    except (gr.RunnerError, OSError, ValueError) as exc:
        result = {'ok': False, 'command': args.command, 'error': str(exc)}
        code = 1
    finally:
        signal.signal(signal.SIGINT, old)
        if ctx is not None and ctx.backend.live and not getattr(
                ctx, 'exit_stowed', False) and args.command not in (
                'status', 'photo'):
            # Disconnecting releases servo torque, so never leave the arm
            # standing up: stow first (the gripper keeps its command).
            result['exit_stow'] = gr.safe_stop(ctx)
        if ctx is not None:
            for part in (ctx.camera, ctx.backend):
                try:
                    part.close()
                except Exception:
                    pass
    print(json.dumps(result, sort_keys=True))
    return code


def run():
    """Console script entry point."""
    sys.exit(main())


if __name__ == '__main__':
    run()
