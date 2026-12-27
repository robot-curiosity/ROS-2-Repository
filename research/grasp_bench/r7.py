"""R7 runner: choose the grasp family from the detector's output (SIM ONLY).

    PYTHONPATH=research python3 -m grasp_bench.r7 run --out-prefix research/results/r7

Inputs (all produced by ``grasp_bench.run``): the TUNE-seed outcomes of every
family, ``research/results/r7_tune_<family>.csv`` (``research/r7_tune_runs.sh``),
and the TEST-seed outcomes of R4, ``grasp_bench_v2_scripted_<family>_test.csv``.
The outcome of a family on an episode is deterministic, so the TEST rows are
replayed: a selector's score is the outcome of the family it picks for the same
(object, error, seed, jaw friction). Nothing is fitted on TEST. The selectors
are fitted, and their one setting each chosen, on TUNE only.

Outputs: ``<prefix>_test.csv`` (one row per selector and arm set),
``<prefix>_choices.csv`` (family picked per class) and
``<prefix>_bandit_curve.csv`` (online learning curve).
"""
import argparse
import csv
import sys

import numpy as np

from grasp_bench import metrics as mt
from grasp_bench import objects as ob
from grasp_bench import strategy as st

TUNE_PATH = 'research/results/r7_tune_%s.csv'
TEST_PATH = 'research/results/grasp_bench_v2_scripted_%s_test.csv'
LAMBDAS = (0.1, 1.0, 10.0)
ALPHAS = (0.05, 0.3, 1.0)
BANDIT_PULLS = 1512          # 3 passes over the 504 TUNE cases, 1 outcome each
BANDIT_SEEDS = (0, 1, 2)
PASSES = 3


def key_rng(key, salt):
    name, err, seed, mu = key
    return np.random.default_rng([seed, st.CLASSES.index(name), err,
                                  int(round(mu * 1000)), salt])


def contexts_for(keys, salt, passes=1):
    """Raw (class, dims) per key and pass, with measurement noise."""
    out = []
    for k in keys:
        row = []
        for p in range(passes):
            cls, dims = st.context_raw(k[0], k[2], k[1],
                                       rng=key_rng(k, salt + 100 * p))
            row.append((cls, dims))
        out.append(row)
    return out


def build(table, keys, arms, salt, passes=1, std=None):
    raw = contexts_for(keys, salt, passes)
    if std is None:
        std = st.standardizer([d for row in raw for _, d in row])
    xs = [[st.features(c, d, *std) for c, d in row] for row in raw]
    cls = [row[0][0] for row in raw]
    outs = [{a: table[k][a] for a in arms} for k in keys]
    return xs, cls, outs, std


def pick_lambda(arms, xs, outs, keys):
    """2-fold split of the TUNE seeds (even/odd seed index); the lambda with
    the most held-out successes of the chosen family wins."""
    seeds = sorted({k[2] for k in keys})
    fold = {s: i % 2 for i, s in enumerate(seeds)}
    best, best_score = None, -1
    for lam in LAMBDAS:
        score = 0
        for hold in (0, 1):
            tr = [i for i, k in enumerate(keys) if fold[k[2]] != hold]
            te = [i for i, k in enumerate(keys) if fold[k[2]] == hold]
            sel = st.LogisticSelector(arms, lam).fit(
                np.array([xs[i][0] for i in tr]), [outs[i] for i in tr])
            for i in te:
                score += outs[i][sel.choose(xs[i][0], None)][0]
        if score > best_score:
            best, best_score = lam, score
    return best, best_score


def train_bandits(arms, xs, outs, alpha_scores=None):
    rewards = [{a: float(o[a][0]) for a in arms} for o in outs]
    scores = {}
    for alpha in ALPHAS:
        _, curve = st.train_bandit(arms, xs, rewards, BANDIT_PULLS, alpha, 0)
        scores[alpha] = curve[-1][1]
    alpha = max(ALPHAS, key=lambda a: (scores[a], -ALPHAS.index(a)))
    pols, curves = [], []
    for seed in BANDIT_SEEDS:
        pol, curve = st.train_bandit(arms, xs, rewards, BANDIT_PULLS, alpha,
                                     seed)
        pols.append(pol)
        curves.append(curve)
    return alpha, scores, pols, curves


def evaluate(selector, keys, xs, cls, table, arms):
    """Per-key chosen arm and outcome (success, lifted, time)."""
    picks, res = [], []
    for i, k in enumerate(keys):
        arm = selector.choose(xs[i][0], cls[i])
        picks.append(arm)
        res.append(table[k][arm])
    return picks, res


def summarize(label, armset, res, ref_success):
    n = len(res)
    k = sum(r[0] for r in res)
    lo, hi = mt.wilson(k, n)
    att = [r[2] for r in res if r[2] > 0]
    b = sum(1 for r, s in zip(res, ref_success) if r[0] and not s)
    c = sum(1 for r, s in zip(res, ref_success) if not r[0] and s)
    return {'arm_set': armset, 'selector': label, 'n': n, 'success': k,
            'rate': round(k / n, 4), 'wilson_lo': round(lo, 4),
            'wilson_hi': round(hi, 4), 'lifted': sum(r[1] for r in res),
            'attempted': len(att),
            'mean_time_s': round(sum(att) / len(att), 2) if att else '',
            'wins_vs_ref': b, 'losses_vs_ref': c}


def run_set(armset, arms, ref_arm, tune, test):
    rows, choices, curves, notes = [], [], [], []
    tkeys = st.complete_keys(tune, arms)
    xs, cls, outs, std = build(tune, tkeys, arms, salt=1, passes=PASSES)
    ukeys = st.complete_keys(test, arms)
    xt, ct, ot, _ = build(test, ukeys, arms, salt=7, passes=1, std=std)

    lookup = st.LookupTable(arms).fit(list(zip(cls, outs)))
    lam, lam_score = pick_lambda(arms, xs, outs, tkeys)
    logi = st.LogisticSelector(arms, lam).fit(
        np.array([row[0] for row in xs]), outs)
    alpha, ascores, pols, bcurves = train_bandits(arms, xs, outs)
    notes.append('%s: TUNE cases %d, TEST cases %d, ridge lambda %s (held-out '
                 'successes %d), LinUCB alpha %s (TUNE reward by alpha %s)' % (
                     armset, len(tkeys), len(ukeys), lam, lam_score, alpha,
                     {a: round(v) for a, v in ascores.items()}))

    ref_success = [table_s[ref_arm][0] for table_s in ot]
    selectors = [(st.Fixed(a), a == ref_arm) for a in arms]
    selectors += [(lookup, False), (logi, False)]
    for sel, _ in selectors:
        picks, res = evaluate(sel, ukeys, xt, ct, test, arms)
        rows.append(summarize(sel.name, armset, res, ref_success))
        if sel.name in ('lookup_table', 'logistic'):
            for ci, cname in enumerate(st.CLASSES):
                mine = [p for p, c in zip(picks, ct) if c == ci]
                for arm in arms:
                    cnt = mine.count(arm)
                    if cnt:
                        choices.append({'arm_set': armset, 'selector': sel.name,
                                        'class': cname, 'arm': arm,
                                        'test_cases': cnt})
    for seed, pol in zip(BANDIT_SEEDS, pols):
        picks, res = evaluate(pol, ukeys, xt, ct, test, arms)
        rows.append(summarize('linucb_seed%d' % seed, armset, res,
                              ref_success))
        for ci, cname in enumerate(st.CLASSES):
            mine = [p for p, c in zip(picks, ct) if c == ci]
            for arm in arms:
                if mine.count(arm):
                    choices.append({'arm_set': armset,
                                    'selector': 'linucb_seed%d' % seed,
                                    'class': cname, 'arm': arm,
                                    'test_cases': mine.count(arm)})
    for seed, curve in zip(BANDIT_SEEDS, bcurves):
        for pull, tot, best in curve:
            curves.append({'arm_set': armset, 'seed': seed, 'pull': pull,
                           'cum_reward': round(tot, 1),
                           'cum_best_arm_in_hindsight': round(best, 1)})
    # Reference points. random_family: expected success of a uniform random
    # pick (exact, the mean over families); best_in_hindsight: some family
    # succeeds on that case (upper bound, not a policy).
    n = len(ukeys)
    exp = sum(o[a][0] for o in ot for a in arms) / len(arms)
    hind = [max(o[a][0] for a in arms) for o in ot]
    k = round(exp)
    lo, hi = mt.wilson(k, n)
    rows.append({'arm_set': armset, 'selector': 'random_family(expected)',
                 'n': n, 'success': round(exp, 1), 'rate': round(exp / n, 4),
                 'wilson_lo': round(lo, 4), 'wilson_hi': round(hi, 4),
                 'lifted': '', 'attempted': '', 'mean_time_s': '',
                 'wins_vs_ref': '', 'losses_vs_ref': ''})
    lo, hi = mt.wilson(sum(hind), n)
    rows.append({'arm_set': armset, 'selector': 'best_in_hindsight(upper bound)',
                 'n': n, 'success': sum(hind), 'rate': round(sum(hind) / n, 4),
                 'wilson_lo': round(lo, 4), 'wilson_hi': round(hi, 4),
                 'lifted': '', 'attempted': '', 'mean_time_s': '',
                 'wins_vs_ref': '', 'losses_vs_ref': ''})
    return rows, choices, curves, notes


def write_csv(path, rows):
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def cmd_run(args):
    tune = st.load_outcomes({a: TUNE_PATH % a for a in st.ARMS_ALL})
    test = st.load_outcomes({a: TEST_PATH % a for a in st.ARMS_ALL})
    all_rows, all_choices, all_curves = [], [], []
    for armset, arms, ref in (('with_yaw', st.ARMS_ALL, 'yaw_aligned'),
                              ('no_yaw', st.ARMS_NO_YAW, 'top_down')):
        rows, choices, curves, notes = run_set(armset, arms, ref, tune, test)
        all_rows += rows
        all_choices += choices
        all_curves += curves
        for n in notes:
            print(n)
    write_csv(args.out_prefix + '_test.csv', all_rows)
    write_csv(args.out_prefix + '_choices.csv', all_choices)
    write_csv(args.out_prefix + '_bandit_curve.csv', all_curves)
    print('%-9s %-32s %5s %8s %6s %17s %7s %5s %5s' % (
        'arm_set', 'selector', 'n', 'success', 'rate', 'wilson 95', 'time_s',
        'win', 'loss'))
    for r in all_rows:
        print('%-9s %-32s %5s %8s %6.3f %8.3f-%.3f %7s %5s %5s' % (
            r['arm_set'], r['selector'], r['n'], r['success'], r['rate'],
            r['wilson_lo'], r['wilson_hi'], r['mean_time_s'],
            r['wins_vs_ref'], r['losses_vs_ref']))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--out-prefix', default='research/results/r7')
    r.set_defaults(func=cmd_run)
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
