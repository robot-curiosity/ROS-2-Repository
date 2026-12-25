"""Explicit absolute deadlines or a fresh configurable wall-clock budget."""
from datetime import datetime


def require_explicit_resume(run,resume):
    if (run/'manifest.json').exists() and not resume:
        raise RuntimeError('Existing run requires explicit --resume; no automatic implicit restart')


def resolve_deadline(end_time,hours,now):
    if hours<=0:
        raise ValueError('Training budget must be positive')
    if end_time:
        parsed=datetime.fromisoformat(end_time)
        if parsed.tzinfo is None:
            raise ValueError('Absolute deadline needs timezone offset')
        deadline=parsed.timestamp()
    else:
        deadline=now+hours*3600
    if deadline<=now:
        raise ValueError('Absolute deadline is in the past')
    return deadline
