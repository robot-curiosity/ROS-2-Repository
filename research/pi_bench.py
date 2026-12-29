"""R24: time the finalists on the Pi 5 (one command, numpy + onnxruntime only).

    cd <repo>/research && python3 pi_bench.py

What it times (wall clock, ``time.perf_counter``):

* NAV: ``step()`` of every nav_bench finalist, inside real nav_bench episodes
  (dense litter, all four layouts, TUNE seed 1000, 120 s of sim time each).
  Only the method's own ``step()`` is timed; the simulator is not. The budget
  is one control period, 1 / rate_hz (the sim calls the method at 10 Hz, the
  behavior rate_hz it copies, so the budget is 100 ms).
* ARM: dev's ``plan_pick_poses`` (closed-form IK, the dev snapshot) on a grid
  of targets across the pick zone, including the unreachable ones.
* POLICY: any ONNX file given with ``--onnx`` (repeat the flag), run with an
  all-zero input. No policy exists yet (the RL items R9-R13, R21 are paused),
  so by default this part reports "none given".

What it does NOT time: the YOLO detector, the camera, the real sonar and drive
nodes, MuJoCo (the grasp planners that need mujoco or scipy: R4/R5 scripted
grasps, R8 trajectories, run in sim only), or ROS 2 overhead. The Pi should be
doing nothing else while this runs; for a more realistic number run it once
idle and once with the detector running (``ros2 run trash_vision detector``)
and pass ``--note "detector running"``.

Output: a table on screen and a JSON file (default
``results/pi_bench/pi_bench_<host>_<date>.json``). Send that file back; the
numbers in it are the only ones to quote. Rule 6 of README.md: numbers made
by running this on a laptop or in the cloud are NOT Pi numbers; the JSON says
which machine it ran on.
"""
import argparse
import datetime
import json
import math
import os
import platform
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

# The nav finalists: name as nav_bench.run.make_method takes it, and where it
# came from. Settings are the ones the earlier items reported, not retuned.
NAV_FINALISTS = (
    ('dev_baseline', 'R1 baseline (dev behavior)'),
    ('stack:', 'R22 full stack (gyro, square search, memory, potfield)'),
    ('stack:search=belief', 'R22 stack with the R15 belief search'),
    ('trk:gyro', 'R20 gyro pose on dev'),
    ('local:potfield,k_rep=0.016,mem=2', 'R17 potential field on dev'),
    ('order:nearest,ms=2', 'R16 item memory, nearest first'),
    ('belief', 'R15 belief-map search'),
    ('glob:astar', 'R18 A* on the sonar grid'),
)
LAYOUT_LITTER = 'dense'
SEED = 1000


def percentile(sorted_vals, q):
    """q in 0..100 of an ascending list (nearest rank)."""
    if not sorted_vals:
        return float('nan')
    k = max(0, min(len(sorted_vals) - 1,
                   int(math.ceil(q / 100.0 * len(sorted_vals))) - 1))
    return sorted_vals[k]


def summarize_ms(samples_s, budget_s=None):
    """Statistics of a list of durations in seconds, reported in ms."""
    ms = sorted(1000.0 * s for s in samples_s)
    out = {'n': len(ms)}
    if not ms:
        return out
    out.update({'mean_ms': statistics.fmean(ms),
                'p50_ms': percentile(ms, 50), 'p95_ms': percentile(ms, 95),
                'p99_ms': percentile(ms, 99), 'max_ms': ms[-1]})
    if budget_s:
        out['budget_ms'] = 1000.0 * budget_s
        out['p99_pct_of_budget'] = 100.0 * out['p99_ms'] / out['budget_ms']
    return out


class Timed:
    """Wraps a nav_bench method and records how long each step() takes."""

    def __init__(self, method):
        self._m = method
        self.samples = []
        self.budget_s = None

    def __getattr__(self, item):
        return getattr(self._m, item)

    def reset(self, info, rng):
        """Remember the control period, then reset the wrapped method."""
        self.budget_s = 1.0 / float(info.rate_hz)
        return self._m.reset(info, rng)

    def step(self, obs):
        """Time the wrapped step."""
        t0 = time.perf_counter()
        act = self._m.step(obs)
        self.samples.append(time.perf_counter() - t0)
        return act


def time_nav_method(name, duration_s):
    """Run one episode per layout; return step timing over all of them."""
    from nav_bench import run as nrun
    from nav_bench import sim
    from nav_bench import world as wl
    samples, budget, collected = [], None, 0
    for layout in wl.LAYOUTS:
        world = wl.make_world(layout, LAYOUT_LITTER, SEED)
        timed = Timed(nrun.make_method(name))
        params = sim.SimParams(duration_s=duration_s)
        row = sim.Episode(world, timed, params, seed=SEED).run()
        samples += timed.samples
        budget = timed.budget_s
        collected += int(row.get('collected', 0) or 0)
    out = summarize_ms(samples, budget)
    out['episodes'] = len(wl.LAYOUTS)
    out['sim_s_each'] = duration_s
    return out


def time_arm(repeats):
    """Dev's plan_pick_poses over a grid of pick-zone targets."""
    from dev_snapshot import arm_logic as al
    cfg = al.PickConfig()
    xs = [cfg.zone_min_x + i * (cfg.zone_max_x - cfg.zone_min_x) / 14.0
          for i in range(15)]
    ys = [-cfg.zone_max_abs_y + j * 2 * cfg.zone_max_abs_y / 14.0
          for j in range(15)]
    samples, ok = [], 0
    for _ in range(repeats):
        for x in xs:
            for y in ys:
                t0 = time.perf_counter()
                poses, _ = al.plan_pick_poses(x, y, cfg)
                samples.append(time.perf_counter() - t0)
                ok += poses is not None
    out = summarize_ms(samples)
    out['targets'] = len(xs) * len(ys)
    out['reachable_fraction'] = ok / float(len(samples))
    return out


def time_onnx(path, runs):
    """Run an ONNX model with a zero input and time session.run()."""
    import numpy as np
    import onnxruntime as ort
    opts = ort.SessionOptions()
    sess = ort.InferenceSession(path, opts,
                                providers=['CPUExecutionProvider'])
    feeds = {}
    for inp in sess.get_inputs():
        shape = [d if isinstance(d, int) and d > 0 else 1 for d in inp.shape]
        dtype = np.float32 if 'float' in inp.type else np.int64
        feeds[inp.name] = np.zeros(shape, dtype=dtype)
    for _ in range(10):
        sess.run(None, feeds)
    samples = []
    for _ in range(runs):
        t0 = time.perf_counter()
        sess.run(None, feeds)
        samples.append(time.perf_counter() - t0)
    out = summarize_ms(samples)
    out['inputs'] = {k: list(v.shape) for k, v in feeds.items()}
    out['file_bytes'] = os.path.getsize(path)
    return out


def _read(path):
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return None


def machine_info():
    """Facts that decide whether a number is a Pi 5 number."""
    info = {'host': platform.node(), 'machine': platform.machine(),
            'python': platform.python_version(),
            'cpu_count': os.cpu_count(),
            'model': (_read('/proc/device-tree/model') or '').strip('\x00'),
            'governor': _read(
                '/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor'),
            'cur_khz': _read(
                '/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq')}
    temp = _read('/sys/class/thermal/thermal_zone0/temp')
    info['temp_c'] = int(temp) / 1000.0 if temp and temp.isdigit() else None
    try:
        out = subprocess.run(['vcgencmd', 'get_throttled'],
                             capture_output=True, text=True, timeout=3)
        info['throttled'] = out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        info['throttled'] = None
    try:
        import numpy
        info['numpy'] = numpy.__version__
    except ImportError:
        info['numpy'] = None
    try:
        import onnxruntime
        info['onnxruntime'] = onnxruntime.__version__
    except ImportError:
        info['onnxruntime'] = None
    info['is_pi5'] = 'Raspberry Pi 5' in info['model']
    return info


def format_table(report):
    """Plain-text table of the whole report."""
    lines = []
    m = report['machine']
    lines.append('Machine: %s %s, %s cores, governor %s, %s C, throttled %s'
                 % (m['model'] or m['machine'], m['host'], m['cpu_count'],
                    m['governor'], m['temp_c'], m['throttled']))
    if not m['is_pi5']:
        lines.append('WARNING: this is NOT a Raspberry Pi 5; these numbers '
                     'are not Pi numbers.')
    if report.get('note'):
        lines.append('Note: %s' % report['note'])
    head = '%-36s %7s %8s %8s %8s %9s %8s' % (
        'method (step, ms)', 'n', 'p50', 'p95', 'p99', 'max', 'p99/bud')
    lines += ['', 'NAV (budget = one control period)', head]
    for name, res in report['nav'].items():
        if 'error' in res:
            lines.append('%-36s ERROR %s' % (name[:36], res['error']))
            continue
        lines.append('%-36s %7d %8.3f %8.3f %8.3f %9.3f %7.2f%%' % (
            name[:36], res['n'], res['p50_ms'], res['p95_ms'], res['p99_ms'],
            res['max_ms'], res.get('p99_pct_of_budget', float('nan'))))
    arm = report['arm']
    lines += ['', 'ARM plan_pick_poses (per call, ms)',
              '%-36s %7d %8.3f %8.3f %8.3f %9.3f   reachable %.0f%%' % (
                  'dev IK, 15x15 pick-zone grid', arm['n'], arm['p50_ms'],
                  arm['p95_ms'], arm['p99_ms'], arm['max_ms'],
                  100 * arm['reachable_fraction'])]
    lines += ['', 'POLICY (onnxruntime, zero input, CPU)']
    if not report['onnx']:
        lines.append('none given (no policy exists yet; use --onnx FILE)')
    for path, res in report['onnx'].items():
        if 'error' in res:
            lines.append('%-36s ERROR %s' % (os.path.basename(path)[:36],
                                              res['error']))
        else:
            lines.append('%-36s %7d %8.3f %8.3f %8.3f %9.3f' % (
                os.path.basename(path)[:36], res['n'], res['p50_ms'],
                res['p95_ms'], res['p99_ms'], res['max_ms']))
    return '\n'.join(lines)


def run(args):
    """Run every part and return the report dict."""
    report = {'date': datetime.datetime.now().isoformat(timespec='seconds'),
              'machine': machine_info(), 'note': args.note,
              'args': {'duration': args.duration, 'arm_repeats': args.arm_repeats,
                       'onnx_runs': args.onnx_runs},
              'nav': {}, 'arm': {}, 'onnx': {}}
    for name, _why in NAV_FINALISTS:
        label = name if name != 'stack:' else 'stack (full)'
        print('timing %s ...' % label, flush=True)
        try:
            report['nav'][label] = time_nav_method(name, args.duration)
        except Exception as exc:    # one broken method must not stop the rest
            report['nav'][label] = {'error': '%s: %s' % (
                type(exc).__name__, exc)}
    print('timing arm IK ...', flush=True)
    report['arm'] = time_arm(args.arm_repeats)
    for path in args.onnx or ():
        print('timing %s ...' % path, flush=True)
        try:
            report['onnx'][path] = time_onnx(path, args.onnx_runs)
        except Exception as exc:
            report['onnx'][path] = {'error': '%s: %s' % (
                type(exc).__name__, exc)}
    after = machine_info()
    report['machine_after'] = {k: after[k] for k in
                               ('temp_c', 'throttled', 'cur_khz')}
    return report


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--duration', type=float, default=120.0,
                    help='sim seconds per nav episode (4 episodes per method)')
    ap.add_argument('--arm-repeats', type=int, default=20)
    ap.add_argument('--onnx', action='append', help='ONNX file to time')
    ap.add_argument('--onnx-runs', type=int, default=500)
    ap.add_argument('--note', default='', help='e.g. "detector running"')
    ap.add_argument('--out', default='')
    ap.add_argument('--quick', action='store_true',
                    help='20 sim seconds, 2 arm repeats (script check only)')
    args = ap.parse_args(argv)
    if args.quick:
        args.duration, args.arm_repeats = 20.0, 2
    report = run(args)
    out = args.out or os.path.join(
        HERE, 'results', 'pi_bench', 'pi_bench_%s_%s.json' % (
            report['machine']['host'] or 'host',
            datetime.date.today().isoformat()))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as fh:
        json.dump(report, fh, indent=1)
    print()
    print(format_table(report))
    print('\nwrote %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
