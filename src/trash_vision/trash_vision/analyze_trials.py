"""Console script: analyze pickup trial logs into a markdown report + charts.

  ros2 run trash_vision analyze_trials [logs or folders] [--out DIR]

Also runnable without ROS: python3 tools/analyze_trials.py. Reads the same
logs as trial_summary (default ~/curiosity_trials) and writes report.md and
SVG charts to --out (default ./trial_report). Simulated runs are ignored
unless --include-sim is given. Numbers come only from the logs.
"""
import argparse
import os
import sys

from trash_vision import trial_log as tl
from trash_vision import trial_report_logic as trl

DEFAULT_DIR = os.path.join('~', 'curiosity_trials')


def main(argv=None):
    """Write the report; return 0 on success, 1 if there is nothing to do."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', nargs='*',
                        help='log files or folders (default: %s)'
                        % DEFAULT_DIR)
    parser.add_argument('--out', default='trial_report',
                        help='folder for report.md and the charts')
    parser.add_argument('--include-sim', action='store_true',
                        help='also count simulated runs (not real results)')
    args = parser.parse_args(argv)
    paths = tl.find_logs(args.paths or [os.path.expanduser(DEFAULT_DIR)])
    if not paths:
        print('No trial logs found.')
        return 1
    records = tl.read_records(paths)
    text, files = trl.build_outputs(
        records, [os.path.basename(p) for p in paths], args.include_sim)
    os.makedirs(args.out, exist_ok=True)
    for name, content in files.items():
        with open(os.path.join(args.out, name), 'w', encoding='utf-8') as fh:
            fh.write(content)
    report = os.path.join(args.out, 'report.md')
    with open(report, 'w', encoding='utf-8') as fh:
        fh.write(text + '\n')
    print(text)
    print('\nwrote %s and %d chart(s)' % (report, len(files)))
    return 0


def run():
    """Entry point for ``ros2 run``."""
    sys.exit(main())


if __name__ == '__main__':
    run()
