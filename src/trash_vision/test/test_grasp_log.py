"""Tests for the shared grasp log format."""
import copy
import json
from pathlib import Path
import re

import pytest
from trash_vision import grasp_log as gl

DOC = Path(__file__).parents[3] / 'docs' / 'GRASP_LOG_FORMAT.md'


def example():
    """Return the example from the format document."""
    text = DOC.read_text(encoding='utf-8')
    return json.loads(re.search(r'```json\n(.*?)```', text, re.S).group(1))


def won(record):
    """Return a copy of the record turned into a success."""
    r = copy.deepcopy(record)
    r['result'].update(success=True, failure=None, hold_s=2.0)
    return r


def test_documented_example_is_valid():
    assert gl.validate(example()) == []


def test_document_lists_every_allowed_value():
    text = DOC.read_text(encoding='utf-8')
    for values in gl.CHOICES.values():
        for v in values:
            assert re.search(r'\b%s\b' % v, text), v


@pytest.mark.parametrize('path', [p for p, f in gl.FIELDS.items() if f[1]])
def test_missing_required_field_is_reported(path):
    r = example()
    *parents, last = path.split('.')
    d = r
    for p in parents:
        d = d[p]
    del d[last]
    assert any(m.startswith(path + ':') for m in gl.validate(r))


@pytest.mark.parametrize('change', [
    {'max_rise_m': 0.05}, {'hold_s': 1.0}, {'failure': 'slipped'},
    {'attempted': False}, {'max_rise_m': None}])
def test_false_success_is_rejected(change):
    r = won(example())
    assert gl.validate(r) == []
    r['result'].update(change)
    assert gl.validate(r)


def test_dry_run_cannot_succeed():
    r = won(example())
    r['source'] = 'dry_run'
    assert gl.validate(r)


def test_failure_needs_a_reason_and_numbers_must_be_finite():
    r = example()
    r['result']['failure'] = None
    assert gl.validate(r)
    r = example()
    r['object']['mass_kg'] = float('nan')
    assert gl.validate(r)
    with pytest.raises(ValueError):
        gl.dumps(r)


def test_read_reports_bad_and_duplicate_lines():
    line = gl.dumps(example())
    records, problems = gl.read([line, '', 'oops', line])
    assert len(records) == 1
    assert len(problems) == 2


def test_retries_are_not_counted_as_first_try():
    first = example()
    second = won(example())
    second['attempt'] = 2
    other = won(example())
    other['trial_id'] = '0002'
    assert gl.summary([first, second, other]) == {
        'trials': 2, 'first_try': 1, 'with_retries': 2}


def test_command_line(tmp_path, capsys):
    f = tmp_path / 'a.jsonl'
    f.write_text(gl.dumps(example()) + '\n', encoding='utf-8')
    assert gl.main([str(f)]) == 0
    f.write_text('{}\n', encoding='utf-8')
    assert gl.main([str(f)]) == 1
    assert 'missing' in capsys.readouterr().out
