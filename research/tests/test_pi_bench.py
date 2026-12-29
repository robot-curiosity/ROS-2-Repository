"""R24: pi_bench works (fast; the numbers it prints are not checked)."""
import json

import pytest

import pi_bench as pb


def test_percentile_nearest_rank():
    vals = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0]
    assert pb.percentile(vals, 50) == 5.0
    assert pb.percentile(vals, 99) == 10.0
    assert pb.percentile(vals, 0) == 1.0
    assert pb.percentile([], 50) != pb.percentile([], 50)   # nan


def test_summarize_converts_to_ms_and_budget():
    out = pb.summarize_ms([0.001] * 99 + [0.010], budget_s=0.1)
    assert out['n'] == 100
    assert out['p50_ms'] == pytest.approx(1.0)
    assert out['max_ms'] == pytest.approx(10.0)
    assert out['budget_ms'] == pytest.approx(100.0)
    assert out['p99_pct_of_budget'] == pytest.approx(1.0)
    assert pb.summarize_ms([]) == {'n': 0}


def test_timed_wrapper_counts_steps_and_delegates():
    class Info:
        rate_hz = 5.0

    class M:
        name = 'm'

        def reset(self, info, rng):
            self.was_reset = True

        def step(self, obs):
            return 'act'

    t = pb.Timed(M())
    t.reset(Info(), None)
    assert t.budget_s == pytest.approx(0.2)
    assert t.step(None) == 'act' and len(t.samples) == 1
    assert t.name == 'm' and t._m.was_reset


def test_nav_timing_runs_one_short_method():
    out = pb.time_nav_method('dev_baseline', 5.0)
    assert out['n'] > 0 and out['episodes'] == 4
    assert out['budget_ms'] > 0 and out['p99_ms'] >= out['p50_ms']


def test_arm_timing_reports_reachable_fraction():
    out = pb.time_arm(1)
    assert out['n'] == 225 and 0.0 < out['reachable_fraction'] <= 1.0


def test_main_writes_json_and_survives_bad_onnx(tmp_path, capsys):
    out = tmp_path / 'r.json'
    rc = pb.main(['--duration', '3', '--arm-repeats', '1', '--out', str(out),
                  '--onnx', str(tmp_path / 'missing.onnx'),
                  '--note', 'unit test'])
    assert rc == 0
    rep = json.loads(out.read_text())
    assert set(rep) >= {'machine', 'nav', 'arm', 'onnx', 'note'}
    assert 'error' in rep['onnx'][str(tmp_path / 'missing.onnx')]
    assert 'dev_baseline' in rep['nav']
    text = capsys.readouterr().out
    assert 'NAV' in text and 'ARM' in text and 'unit test' in text
