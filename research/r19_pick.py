"""R19 driver: tune each steering law on TUNE seeds, then run TEST once.

    python3 research/r19_pick.py tune   # one setting per law, 2 TUNE seeds
    python3 research/r19_pick.py gate   # relook gate, 2 TUNE seeds
    python3 research/r19_pick.py test   # every row once on 10 TEST seeds

Each phase skips a CSV that already exists. Results: research/results/r19/.
SIM ONLY. The setting of a law is chosen by the root-mean-square pick error
(true item position against the stand-off point 0.48 m, 0 m, over the picks
of the 24 TUNE episodes), lower is better.
"""
import json
import math
import os
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
from r14_pick import read  # noqa: E402

ROOT = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(ROOT, 'results', 'r19')
CHOSEN = os.path.join(OUT, 'chosen.json')
# The one setting each law is tuned on: two values, same budget for all.
GRID = {
    'turn': ('tol', (0.05, 0.12)),
    'polar': ('ka', (1.5, 3.0)),
    'pursuit': ('ld', (0.3, 0.6)),
    'pid': ('kd', (0.3, 0.8)),
}
TIGHT = 'tolx=0.01,ltol=0.015'     # stop rule: 1 cm forward, 1.5 cm sideways
GATES = (0.10, 0.25)               # relook gate, m (tuned)
STAND = (0.48, 0.0)                # blind_pick_x in robot.yaml


def tag(name):
    """File tag of a method name."""
    return name.replace(':', '_').replace('=', '_').replace(',', '_')


def run(name, seeds, extra=(), prefix='tune'):
    """Run one method (skipping an existing CSV) and return its path."""
    path = os.path.join(OUT, '%s_%s.csv' % (prefix, tag(name)))
    if not os.path.exists(path):
        cmd = [sys.executable, '-m', 'nav_bench.run', '--method', name,
               '--seeds', seeds, '--out', path] + list(extra)
        env = dict(os.environ, PYTHONPATH=ROOT)
        subprocess.run(cmd, check=True, env=env, cwd=os.path.dirname(ROOT))
    return path


def pick_points(rows):
    """[(x, y)] true item position at every pick with an item nearby."""
    pts = []
    for r in rows:
        for q in str(r.get('pick_errors', '')).split(';'):
            if ':' not in q:
                continue
            x, _, y = q.partition(':')
            x, y = float(x), float(y)
            if math.isfinite(x) and math.isfinite(y):
                pts.append((x, y))
    return pts


def rms(rows):
    """Root-mean-square distance of the picks from the stand-off point."""
    pts = pick_points(rows)
    if not pts:
        return float('inf')
    return math.sqrt(sum((x - STAND[0]) ** 2 + (y - STAND[1]) ** 2
                         for x, y in pts) / len(pts))


def method_name(law, opt=None, extra=''):
    """'appr:polar,ka=3,lat=1' style name (lat=1 unless ``extra`` has it)."""
    parts = [law]
    if opt:
        parts.append('%s=%g' % opt)
    parts.append(extra or 'lat=1')
    return 'appr:' + ','.join(p for p in parts if p)


def load():
    """The chosen settings so far."""
    if os.path.exists(CHOSEN):
        with open(CHOSEN) as fh:
            return json.load(fh)
    return {}


def phase_tune():
    """Each law at both settings of its parameter on 2 TUNE seeds."""
    chosen = load()
    for law, (key, values) in GRID.items():
        scores = []
        for v in values:
            path = run(method_name(law, (key, v)), 'tune', ['--n-seeds', '2'])
            scores.append((rms(read(path)), v))
        best = min(scores)
        chosen[law] = {'opt': [key, best[1]],
                       'tune_rms_m': {str(v): s for s, v in scores}}
    with open(CHOSEN, 'w') as fh:
        json.dump(chosen, fh, indent=1, sort_keys=True)


def phase_gate():
    """Relook gate 0.10 or 0.25 m on 2 TUNE seeds (the first relook version
    had no gate and halved items per minute: see RESULTS.md)."""
    chosen = load()
    scores = []
    for g in GATES:
        path = run('appr:dev,lat=1,relook=3,gate=%g' % g, 'tune',
                   ['--n-seeds', '2'])
        scores.append((rms(read(path)), g))
    chosen['relook_gate'] = {'opt': min(scores)[1],
                             'tune_rms_m': {str(g): s for s, g in scores}}
    with open(CHOSEN, 'w') as fh:
        json.dump(chosen, fh, indent=1, sort_keys=True)


def test_rows():
    """[(label, method name)] of every TEST row, in table order."""
    c = load()
    rows = [('dev_baseline (lat=0)', 'appr:dev,lat=0'),
            ('dev + seen_pose', 'appr:dev,lat=1')]
    for law in GRID:
        key, val = c[law]['opt']
        rows.append((law, method_name(law, (key, val))))
    rows += [
        ('dev, tight stop', 'appr:dev,lat=1,' + TIGHT),
        ('dev, relook 3 (first version, no gate)',
         'appr:dev,lat=1,relook=3'),
        ('dev, relook 3, tight stop (first version, no gate)',
         'appr:dev,lat=1,relook=3,' + TIGHT),
        ('dev, blind from 0.80', 'appr:dev,lat=1,trig=0.8'),
        ('dev, blind from first sight', 'appr:dev,lat=1,full=1'),
        ('dev, blind speed 0.2', 'appr:dev,lat=1,bspeed=0.2'),
    ]
    if 'relook_gate' in c:
        g = c['relook_gate']['opt']
        rows += [
            ('dev, relook 3, gated', 'appr:dev,lat=1,relook=3,gate=%g' % g),
            ('dev, relook 3, gated, tight stop',
             'appr:dev,lat=1,relook=3,gate=%g,%s' % (g, TIGHT))]
    return rows


def phase_test():
    """Every row once on all 10 TEST seeds."""
    for _, name in test_rows():
        run(name, 'test', prefix='test')


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    {'tune': phase_tune, 'gate': phase_gate,
     'test': phase_test}[sys.argv[1]]()
