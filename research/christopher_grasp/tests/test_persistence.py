from datetime import datetime, timezone
from pathlib import Path
from so101_rl.persistence import deadline_timestamp, RunLock
import pytest


def test_budget_is_bounded_by_end_time():
    now=datetime(2026,12,6,20,tzinfo=timezone.utc)
    assert deadline_timestamp(now.timestamp(),8,'2026-12-06T22:00:00+00:00') == datetime(2026,12,6,22,tzinfo=timezone.utc).timestamp()
    assert deadline_timestamp(now.timestamp(),.5,'2026-12-06T22:00:00+00:00') == now.timestamp()+1800


def test_duplicate_live_run_is_rejected(tmp_path):
    with RunLock(tmp_path):
        with pytest.raises(RuntimeError,match='running'):
            with RunLock(tmp_path):
                pass
    assert not (tmp_path/'run.lock').exists()
