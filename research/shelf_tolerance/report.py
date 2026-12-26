"""Markdown tables from the M6 sweep CSVs (SIM ONLY).

    python3 research/shelf_tolerance/report.py research/results/shelf_tolerance_v1_AC_summary.csv ...
"""
import csv
import sys


def main(paths):
    rows = [r for p in paths for r in csv.DictReader(open(p))]
    print('| layout | rail top m | shelf mm | routes | pickup fails | lift | release | travel |')
    print('|---|---|---|---|---|---|---|---|')
    for r in rows:
        print('| %s | %s | %s | %s/%s | %s | %s | %s | %s |' % (
            r['layout'], r['rail_top_m'], r['shelf_mm'], r['ok'], r['n'],
            r['fail_pickup'], r['fail_lift'], r['fail_release'], r['fail_travel']))


if __name__ == '__main__':
    main(sys.argv[1:])
