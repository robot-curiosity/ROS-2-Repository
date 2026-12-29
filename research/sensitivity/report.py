"""Tables and plots for R23 from research/results/r23 (SIM ONLY).

    PYTHONPATH=research python3 -m sensitivity.report
Writes research/results/r23/tables.md, morris.png and sobol.png.
"""
import json
import os

import numpy as np

from sensitivity import designs as ds
from sensitivity import factors as fc
from sensitivity import run

OUT = run.OUT
R = 10
MAIN = ('items_per_min', 'frac_collected')
LABEL = {'items_per_min': 'items per minute',
         'frac_collected': 'fraction collected',
         'collisions': 'collisions per episode'}


def morris_table():
    """{output: (mu, mu_star, sigma)} and the design."""
    pts, order = run.morris_points(R)
    y = run.read_outputs(os.path.join(OUT, 'morris_points.csv'), len(pts))
    res = {}
    for o in MAIN + ('collisions',):
        ee = ds.signed_effects(pts, y[o], fc.K, R, order)
        res[o] = ds.morris_summary(ee)
    return res, y


def sobol_table():
    """{output: indices dict} for the factors in sobol_factors.json."""
    with open(os.path.join(OUT, 'sobol_factors.json')) as fh:
        cfg = json.load(fh)
    names, n = cfg['factors'], cfg['n']
    pts = run.sobol_points(names, n)
    y = run.read_outputs(os.path.join(OUT, 'sobol_points.csv'), len(pts))
    return names, n, {o: ds.sobol_indices(y[o], len(names), n)
                      for o in MAIN}


def write_tables():
    """Write tables.md and return its text."""
    res, _ = morris_table()
    lines = ['# R23 sensitivity tables (SIM ONLY)', '',
             'Morris: %d trajectories x %d factors = %d points, each the mean '
             'of 6 conditions (one seed). mu* = typical output change when the '
             'factor moves across its whole range (units of the output); '
             'sigma = spread of that change (interactions or curvature).' % (
                 R, fc.K, R * (fc.K + 1)), '']
    for o in MAIN + ('collisions',):
        mu, ms, sg = res[o]
        lines += ['## Morris, %s' % LABEL[o], '',
                  '| rank | factor | range | mu* | mu | sigma |',
                  '|---|---|---|---|---|---|']
        for rank, i in enumerate(np.argsort(-ms), 1):
            f = fc.FACTORS[i]
            lines.append('| %d | %s | %g to %g %s (nominal %g) | %.3f | %+.3f '
                         '| %.3f |' % (rank, f[0], f[1], f[2], f[4], f[3],
                                       ms[i], mu[i], sg[i]))
        lines.append('')
    try:
        names, n, sob = sobol_table()
    except (FileNotFoundError, KeyError):
        sob = None
    if sob:
        for o in MAIN:
            s = sob[o]
            lines += ['## Sobol, %s (N=%d, %d points, bootstrap 95%%)' % (
                LABEL[o], n, n * (len(names) + 2)), '',
                '| factor | S1 (first order) | ST (total) |', '|---|---|---|']
            for i in np.argsort(-s['st']):
                lines.append('| %s | %.2f (%.2f to %.2f) | %.2f (%.2f to %.2f) |'
                             % (names[i], s['s1'][i], *s['s1_ci'][i],
                                s['st'][i], *s['st_ci'][i]))
            lines += ['', 'Variance of the output over the design: %.4g. '
                      'Sum of S1 = %.2f (less than 1 means interactions).' % (
                          s['var'], s['s1'].sum()), '']
    text = '\n'.join(lines)
    with open(os.path.join(OUT, 'tables.md'), 'w') as fh:
        fh.write(text + '\n')
    return text


def plots():
    """Morris mu*-sigma plot and Sobol bars."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    res, _ = morris_table()
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    for ax, o in zip(axes, MAIN):
        _mu, ms, sg = res[o]
        ax.scatter(ms, sg, color='#2a6f97')
        for i, name in enumerate(fc.NAMES):
            ax.annotate(name, (ms[i], sg[i]), fontsize=7,
                        xytext=(3, 3), textcoords='offset points')
        top = max(ms.max(), sg.max()) * 1.05
        ax.plot([0, top], [0, top], color='0.7', lw=0.8)
        ax.set_xlabel('mu* (importance)')
        ax.set_ylabel('sigma (interaction / curvature)')
        ax.set_title('Morris: %s (sim only)' % LABEL[o], fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'morris.png'), dpi=110)
    plt.close(fig)
    try:
        names, _n, sob = sobol_table()
    except (FileNotFoundError, KeyError):
        return
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), sharey=True)
    x = np.arange(len(names))
    for ax, o in zip(axes, MAIN):
        s = sob[o]
        ax.bar(x - 0.2, s['s1'], 0.4, label='S1', color='#2a6f97')
        ax.bar(x + 0.2, s['st'], 0.4, label='ST', color='#e07a1f')
        ax.errorbar(x + 0.2, s['st'], yerr=[s['st'] - s['st_ci'][:, 0],
                                            s['st_ci'][:, 1] - s['st']],
                    fmt='none', ecolor='k', lw=0.8)
        ax.set_xticks(x)
        ax.set_xticklabels(names, rotation=40, ha='right', fontsize=8)
        ax.set_title('Sobol: %s (sim only)' % LABEL[o], fontsize=10)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'sobol.png'), dpi=110)
    plt.close(fig)


if __name__ == '__main__':
    print(write_tables())
    plots()
