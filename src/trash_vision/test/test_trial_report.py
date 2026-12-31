"""Tests for the trial results analysis (synthetic logs)."""
import json
import math
import os
import xml.etree.ElementTree as ET

import pytest

from trash_vision import analyze_trials as at
from trash_vision import behavior_logic as bl
from trash_vision import trial_log as tl
from trash_vision import trial_report_logic as trl


def rec(ok, litter='can', surface='grass', lighting='sun', t0=0.0, dt=10.0,
        reason=None, run='r1'):
    return {'run': run, 't_start': t0, 't_end': t0 + dt, 'success': ok,
            'litter_type': litter, 'surface': surface, 'lighting': lighting,
            'failure_reason': None if ok else (reason or 'pick_failed'),
            'approached': True, 'picked': ok}


def test_wilson_known_values():
    lo, hi = trl.wilson_interval(8, 10)
    assert lo == pytest.approx(0.4902, abs=1e-3)
    assert hi == pytest.approx(0.9433, abs=1e-3)
    lo, hi = trl.wilson_interval(0, 10)
    assert lo == 0.0 and hi == pytest.approx(0.2775, abs=1e-3)
    lo, hi = trl.wilson_interval(10, 10)
    assert hi == pytest.approx(1.0) and lo == pytest.approx(0.7225, abs=1e-3)
    assert trl.wilson_interval(0, 0) == (0.0, 1.0)


def test_wilson_contains_rate_and_shrinks_with_n():
    for k, n in ((1, 3), (5, 10), (50, 100)):
        lo, hi = trl.wilson_interval(k, n)
        assert 0.0 <= lo <= k / n <= hi <= 1.0
    w_small = trl.wilson_interval(5, 10)
    w_big = trl.wilson_interval(50, 100)
    assert (w_big[1] - w_big[0]) < (w_small[1] - w_small[0])


def test_group_stats_rate_time_and_failures():
    records = [rec(True, dt=10), rec(True, dt=20), rec(True, dt=60),
               rec(False, reason='target_lost'),
               rec(False, reason='target_lost'), rec(False)]
    s = trl.group_stats(records)
    assert s['attempts'] == 6 and s['successes'] == 3
    assert s['rate'] == 0.5
    assert s['mean_time'] == 30.0 and s['median_time'] == 20.0
    assert s['failures'] == {'target_lost': 2, 'pick_failed': 1}
    assert s['low'] < 0.5 < s['high']


def test_time_ignores_failures_and_bad_times():
    bad = rec(True)
    bad['t_end'] = None
    s = trl.group_stats([rec(True, dt=8), bad, rec(False, dt=500)])
    assert s['mean_time'] == 8.0 and s['timed'] == 1
    assert trl.duration({'t_start': 5, 't_end': 4}) is None
    assert trl.duration({'t_start': 'x', 't_end': 4}) is None
    assert trl.duration({'t_start': 0, 't_end': math.inf}) is None
    assert trl.group_stats([rec(False)])['mean_time'] is None


def test_grouping_labels_missing_as_unknown():
    old = rec(True)
    del old['surface']
    blank = rec(False, surface='  ')
    result = trl.analyze([rec(True), old, blank, rec(True, surface='gravel')])
    rows = dict(result['dimensions']['surface'])
    assert set(rows) == {'grass', 'gravel', trl.UNKNOWN}
    assert rows[trl.UNKNOWN]['attempts'] == 2
    assert rows['gravel']['rate'] == 1.0


def test_sim_records_are_dropped_by_default():
    records = [rec(True), rec(True, run='sim'), dict(rec(True), mode='sim')]
    assert trl.analyze(records)['overall']['attempts'] == 1
    assert trl.analyze(records)['dropped_sim'] == 2
    assert trl.analyze(records, include_sim=True)['overall']['attempts'] == 3


def test_empty_report_is_placeholder_only():
    text, files = trl.build_outputs([], include_sim=False)
    assert trl.PLACEHOLDER in text
    assert files == {}
    text, _ = trl.build_outputs([rec(True, run='sim')])
    assert trl.PLACEHOLDER in text and '1 simulated' in text


def test_report_tables_and_small_sample_warning():
    records = ([rec(True, litter='can')] * 3 + [rec(False, litter='bottle')]
               + [rec(False, litter='can', reason='target_lost')])
    text, files = trl.build_outputs(records, ['a.jsonl'])
    assert '## By litter type' in text and '| can | 4 | 3 |' in text
    assert '| bottle | 1 | 0 |' in text
    assert 'do not quote' in text
    assert 'target_lost' in text and 'a.jsonl' in text
    assert 'rate_by_litter_type.svg' in files
    assert 'failure_reasons.svg' in files
    assert '![rate by litter type](rate_by_litter_type.svg)' in text


def test_report_without_lighting_says_not_recorded():
    old = [dict(rec(True), lighting=None)] * 2
    text, files = trl.build_outputs(old)
    assert 'Not recorded in these logs (set `trial_lighting`' in text
    assert 'rate_by_lighting.svg' not in files


def test_svgs_are_valid_xml_and_escape_labels():
    rows = trl.by_dimension([rec(True, litter='a<b&c'), rec(False)],
                            'litter_type')
    svg = trl.svg_rate_chart('Rate & <test>', rows)
    root = ET.fromstring(svg)
    assert root.tag.endswith('svg')
    assert 'a&lt;b&amp;c' in svg
    fail = trl.svg_failure_chart('f', {'x': 3, 'y<1': 1})
    ET.fromstring(fail)
    ET.fromstring(trl.svg_failure_chart('empty', {}))


def test_cli_writes_report_and_charts(tmp_path, capsys):
    log = tmp_path / 'logs' / 'run_1.jsonl'
    log.parent.mkdir()
    lines = [json.dumps(rec(i % 2 == 0)) for i in range(6)]
    log.write_text('\n'.join(lines) + '\nnot json\n')
    out = tmp_path / 'out'
    assert at.main([str(log.parent), '--out', str(out)]) == 0
    assert (out / 'report.md').read_text().startswith('# Pickup trial')
    assert (out / 'rate_by_surface.svg').exists()
    assert '3 | 50%' in capsys.readouterr().out


def test_cli_no_logs_returns_one(tmp_path, capsys):
    assert at.main([str(tmp_path), '--out', str(tmp_path / 'o')]) == 1
    assert 'No trial logs' in capsys.readouterr().out


def test_cli_sim_only_log_says_placeholder(tmp_path):
    log = tmp_path / 's.jsonl'
    log.write_text(json.dumps(rec(True, run='sim')) + '\n')
    assert at.main([str(log), '--out', str(tmp_path / 'o')]) == 0
    assert trl.PLACEHOLDER in (tmp_path / 'o' / 'report.md').read_text()
    assert not (tmp_path / 'o' / 'rate_by_surface.svg').exists()


def test_recorder_writes_surface_and_lighting():
    out = []
    m = bl.BehaviorMachine()
    r = tl.TrialRecorder(m, out.append, 'r1', surface='concrete',
                         lighting='shade')
    target = {'detected': True, 'confidence': 0.9, 'horizontal_error': 0.0,
              'floor_point_normalized': {'x': 0.5, 'y': 0.3},
              'class_name': 'can'}
    m.step(0.0, target, [5.0, 5.0], [5.0, 5.0], [5.0, 5.0], [5.0, 5.0])
    r.update(0.0, target)
    m.step(10.0, None, [5.0, 5.0], [5.0, 5.0], [5.0, 5.0], [5.0, 5.0])
    r.update(10.0, None)
    assert len(out) == 1
    assert out[0]['surface'] == 'concrete'
    assert out[0]['lighting'] == 'shade'
    r2 = tl.TrialRecorder(bl.BehaviorMachine(), out.append)
    assert r2._surface == tl.UNKNOWN and r2._lighting == tl.UNKNOWN


def test_tool_wrapper_and_console_script_exist():
    here = os.path.dirname(__file__)
    root = os.path.abspath(os.path.join(here, '..', '..', '..'))
    assert os.path.exists(os.path.join(root, 'tools', 'analyze_trials.py'))
    with open(os.path.join(here, '..', 'setup.py'), encoding='utf-8') as fh:
        assert 'analyze_trials = trash_vision.analyze_trials:run' in fh.read()


def test_behavior_node_and_yaml_declare_trial_labels():
    here = os.path.dirname(__file__)
    pkg = os.path.join(here, '..')
    with open(os.path.join(pkg, 'trash_vision', 'behavior_node.py'),
              encoding='utf-8') as fh:
        node = fh.read()
    with open(os.path.join(pkg, 'config', 'robot.yaml'),
              encoding='utf-8') as fh:
        cfg = fh.read()
    for name in ('trial_surface', 'trial_lighting'):
        assert "declare_parameter('%s'" % name in node
        assert name + ':' in cfg
