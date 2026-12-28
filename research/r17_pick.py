"""R17 driver: tune each planner on TUNE seeds, then run TEST once (SIM ONLY).

    python3 research/r17_pick.py tune     # one setting each, 2 TUNE seeds
    python3 research/r17_pick.py mem      # sonar memory 0 or 2 s, 2 TUNE seeds
    python3 research/r17_pick.py test     # every planner once on 10 TEST seeds
    python3 research/r17_pick.py stress   # slower sonar cycle, first 5 TEST seeds

Every phase skips a CSV that already exists, so a phase can be repeated.
Results go to research/results/r17/.
"""
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import read  # noqa: E402

ROOT = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(ROOT, 'results', 'r17')
# The one setting each planner is tuned on: two values, same budget for all.
GRID = {
    'potfield': ('k_rep', (0.004, 0.016)),
    'vfh': ('enlarge', (0.40, 0.55)),
    'dwa': ('w_clear', (0.5, 2.0)),
    'pursuit': ('brake', (0.25, 0.6)),
    'mppi': ('lam', (0.5, 2.0)),
}
MEMORIES = (0.0, 2.0)
STRESS_GAP = 0.15          # s sonar settle gap (sim default 0.06)
STRESS_STALE = 4.0         # s, dev's sonar_stale_timeout for that test (dev: 2.0)
CHOSEN = os.path.join(OUT, 'chosen.json')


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


def ipm(path):
    """Items per minute of a result CSV."""
    return mt.summarize(read(path))['items_per_min']


def load():
    """The chosen settings so far."""
    if os.path.exists(CHOSEN):
        with open(CHOSEN) as fh:
            return json.load(fh)
    return {}


def save(chosen):
    """Write the chosen settings."""
    with open(CHOSEN, 'w') as fh:
        json.dump(chosen, fh, indent=1, sort_keys=True)


def method_name(planner, opt=None, mem=0.0, gap_tag=False):
    """'local:dwa,w_clear=0.5,mem=2' style name."""
    parts = [planner]
    if opt:
        parts.append('%s=%g' % opt)
    if mem:
        parts.append('mem=%g' % mem)
    return 'local:' + ','.join(parts)


def phase_tune():
    """Each planner at both settings of its parameter on 2 TUNE seeds."""
    chosen = load()
    for planner, (key, values) in GRID.items():
        scores = []
        for v in values:
            path = run(method_name(planner, (key, v)), 'tune',
                       ['--n-seeds', '2'])
            scores.append((ipm(path), -v, v))
        best = max(scores)
        chosen.setdefault(planner, {})
        chosen[planner]['opt'] = [key, best[2]]
        chosen[planner]['tune'] = {str(v): s for s, _, v in
                                   [(a, b, c) for a, b, c in scores]}
    save(chosen)


def phase_mem():
    """Sonar memory 0 or 2 s per planner at its chosen setting, 2 seeds."""
    chosen = load()
    for planner in list(GRID) + ['filter']:
        opt = tuple(chosen[planner]['opt']) if planner in GRID else None
        scores = []
        for mem in MEMORIES:
            path = run(method_name(planner, opt, mem), 'tune',
                       ['--n-seeds', '2'])
            scores.append((ipm(path), -mem, mem))
        best = max(scores)
        chosen.setdefault(planner, {})
        chosen[planner]['mem'] = best[2]
        chosen[planner]['tune_mem'] = {str(m): s for s, _, m in scores}
    save(chosen)


def final_names():
    """Method names with the chosen settings, one per planner."""
    chosen = load()
    names = {}
    for planner in ['filter'] + list(GRID):
        c = chosen[planner]
        opt = tuple(c['opt']) if 'opt' in c else None
        names[planner] = method_name(planner, opt, c.get('mem', 0.0))
    return names


def phase_test():
    """Every planner once on all 10 TEST seeds."""
    for name in final_names().values():
        run(name, 'test', prefix='test')


def stress_name(name):
    """The method name with the longer stale timeout added."""
    if name == 'dev_baseline':
        return 'dev_baseline:stale=%g' % STRESS_STALE
    return name + ',stale=%g' % STRESS_STALE


def phase_stress():
    """Dev and every planner with a slower sonar cycle, 5 TEST seeds.

    The sonar cycle is 2.1 times longer (gap 0.15 s), so dev's 2.0 s stale
    timeout would freeze every method (see the ``frozen_*`` files: the first
    attempt without the longer timeout); all rows use ``stale=4``.
    """
    extra = ['--n-seeds', '5', '--sonar-gap', str(STRESS_GAP)]
    run(stress_name('dev_baseline'), 'test', extra, prefix='stress')
    for name in final_names().values():
        run(stress_name(name), 'test', extra, prefix='stress')


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    {'tune': phase_tune, 'mem': phase_mem, 'test': phase_test,
     'stress': phase_stress}[sys.argv[1]]()
