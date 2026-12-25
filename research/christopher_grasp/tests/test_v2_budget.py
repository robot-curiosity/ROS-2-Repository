from datetime import datetime
import pytest
from so101_rl_v2.budget import resolve_deadline
from so101_rl_v2.budget import require_explicit_resume


def test_new_eight_hour_run_crosses_midnight_without_reusing_old_date():
    start=datetime.fromisoformat('2026-12-08T23:30:00-08:00').timestamp()
    assert resolve_deadline(None,8,start)==datetime.fromisoformat('2026-12-09T07:30:00-08:00').timestamp()
    explicit='2026-12-09T06:00:00-08:00'
    assert resolve_deadline(explicit,8,start)==datetime.fromisoformat(explicit).timestamp()


def test_explicit_past_deadline_and_naive_time_are_rejected():
    now=datetime.fromisoformat('2026-12-08T23:30:00-08:00').timestamp()
    with pytest.raises(ValueError): resolve_deadline('2026-12-06T17:35:00-08:00',8,now)
    with pytest.raises(ValueError): resolve_deadline('2026-12-09T07:30:00',8,now)


def test_existing_run_never_becomes_an_implicit_resume(tmp_path):
    (tmp_path/'manifest.json').write_text('{}')
    with pytest.raises(RuntimeError,match='explicit'):
        require_explicit_resume(tmp_path,False)
    require_explicit_resume(tmp_path,True)
