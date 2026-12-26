"""Tables for the M7 drop study from the CSVs of ``drop_run`` (SIM ONLY).

    PYTHONPATH=research python3 -m grasp_bench.drop_table research/results/grasp_bench_v2_m7_main_test_*.csv

Stages are cumulative and counted out of ALL requests in the file: route
found, held after the lift, still held at the release pose, in the bag, and
no hard contact (an arm, shelf or mast pair above 5 N; touching the bag, the
floor or the item is not counted). Success rates carry a Wilson 95 percent
interval (research/README.md rule 4).
"""
import csv
import json
import sys

from grasp_bench.metrics import wilson

STAGES = ('route', 'held_lift', 'held_carry', 'in_bag', 'all_four')
STAGE_LABELS = ('route found', 'held after lift', 'held at release',
                'in the bag', 'in bag, no hard contact')


def read_rows(paths):
    """Rows of one or more CSVs (list of dicts)."""
    rows = []
    for path in paths:
        with open(path, newline='') as fh:
            rows += list(csv.DictReader(fh))
    return rows


def stage_flags(row):
    """Cumulative stage flags of one request: 1 only if all earlier ones are."""
    route = int(row['route'])
    lift = route and int(row['held_lift'])
    carry = lift and int(row['held_carry'])
    in_bag = carry and int(row['in_bag'])
    every = in_bag and int(row['no_hard'])
    return dict(zip(STAGES, (route, lift, carry, in_bag, every)))


def stage_counts(rows):
    """(n, [counts per stage]) for a list of rows."""
    counts = [0] * len(STAGES)
    for r in rows:
        for i, key in enumerate(STAGES):
            counts[i] += stage_flags(r)[key]
    return len(rows), counts


def fmt(k, n):
    lo, hi = wilson(k, n)
    return '%d/%d = %.3f (%.3f-%.3f)' % (k, n, k / n if n else float('nan'),
                                         lo, hi)


def group(rows, keys):
    out = {}
    for r in rows:
        out.setdefault(tuple(r[k] for k in keys), []).append(r)
    return dict(sorted(out.items()))


def stage_table(rows, keys):
    """Markdown table: one line per group, one column per stage."""
    head = '| %s | %s |' % (' / '.join(keys),
                           ' | '.join(STAGE_LABELS))
    lines = [head, '|' + '---|' * (len(STAGE_LABELS) + 1)]
    for key, rs in group(rows, keys).items():
        n, counts = stage_counts(rs)
        lines.append('| %s | %s |' % (
            ' / '.join(key), ' | '.join(fmt(c, n) for c in counts)))
    return '\n'.join(lines)


def misses(rows):
    """Count of misses by reason among requests held at the release pose."""
    out = {}
    for r in rows:
        if int(r['held_carry']) and not int(r['in_bag']):
            out[r['miss']] = out.get(r['miss'], 0) + 1
    return out


def dropped_in_transit(rows):
    """Requests that were held after the lift but not at the release pose."""
    return sum(1 for r in rows if int(r['held_lift'])
               and not int(r['held_carry']))


def pair_table(rows):
    """Markdown table of contacts by pair over the carry and the drop.

    Peak force (N), deepest penetration (mm) and the number of requests in
    which the pair touched. Forces of rigid contacts against a position
    controlled arm are solver numbers, not loads on a real part.
    """
    pairs = {}
    for r in rows:
        if not int(r['held_carry']):
            continue
        for key, (force, depth, n) in json.loads(r['pairs_json']).items():
            rec = pairs.setdefault(key, [0.0, 0.0, 0])
            rec[0] = max(rec[0], force)
            rec[1] = max(rec[1], depth)
            rec[2] += 1
    lines = ['| pair | requests touching | peak force (N) | deepest (mm) |',
             '|---|---|---|---|']
    for key, (force, depth, n) in sorted(pairs.items()):
        lines.append('| %s | %d | %.1f | %.1f |' % (key, n, force, depth * 1000))
    return '\n'.join(lines)


def main(argv=None):
    """Print the tables of the given CSV files."""
    paths = (argv if argv is not None else sys.argv[1:])
    if not paths:
        print(__doc__)
        return 1
    rows = read_rows(paths)
    print('Requests: %d\n' % len(rows))
    print(stage_table(rows, ('variant',)))
    print('\nBy object\n')
    print(stage_table(rows, ('variant', 'object')))
    print('\nBy jaw friction\n')
    print(stage_table(rows, ('variant', 'obj_mu')))
    for key, rs in group(rows, ('variant',)).items():
        print('\n%s: misses among items held at release: %s; dropped before '
              'release: %d; unstable simulations: %d' % (
                  key[0], misses(rs), dropped_in_transit(rs),
                  sum(1 for r in rs if r['miss'] == 'unstable')))
    print('\nContacts by pair (items held at release)\n')
    for key, rs in group(rows, ('variant',)).items():
        print('%s\n' % key[0])
        print(pair_table(rs))
        print()
    return 0


if __name__ == '__main__':
    sys.exit(main())
