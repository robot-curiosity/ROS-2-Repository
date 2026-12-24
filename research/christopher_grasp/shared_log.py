"""Offline adapter for NEW attempts with the shared success criterion."""
import importlib.util
from pathlib import Path

_PATH = Path(__file__).resolve().parents[2] / "src/trash_vision/trash_vision/grasp_log.py"
_spec = importlib.util.spec_from_file_location("curiosity_shared_log", _PATH)
grasp_log = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(grasp_log)


def arm_xyz(world_xyz, mount_xyz):
    """Aligned axes only. Both arguments are in metres in the same world."""
    if world_xyz is None:
        return None
    if len(world_xyz) != 3 or len(mount_xyz) != 3:
        raise ValueError("Expected three coordinates")
    return [v - t for v, t in zip(world_xyz, mount_xyz)]


def attempt_line(*, run_id, trial_id, attempt, time_utc, engine, code_commit,
                 planner, setup, object_info, estimate, attempted, failure,
                 shared_success, grasp_xyz_m=None, max_rise_m=None,
                 hold_s=None, duration_s=None, notes=None):
    """Serialize one simulation attempt. Never infer a pass from legacy held_s.

    shared_success must be supplied by the shared-rule judge. Use False for
    a rejected request and None if the outcome is unknown (refused).
    """
    if type(shared_success) is not bool:
        raise ValueError("Missing shared verdict; legacy results cannot be exported")
    record = dict(
        schema=grasp_log.SCHEMA, source="sim", engine=engine,
        code_commit=code_commit, run_id=run_id, trial_id=trial_id,
        attempt=attempt, time_utc=time_utc, planner=planner, setup=setup,
        object=object_info, estimate=estimate, notes=notes,
        command=dict(grasp_xyz_m=grasp_xyz_m),
        result=dict(attempted=attempted, success=shared_success, failure=failure,
                    max_rise_m=max_rise_m, hold_s=hold_s, duration_s=duration_s),
    )
    return grasp_log.dumps(record)


def counts(lines):
    records, problems = grasp_log.read(lines)
    if problems:
        raise ValueError("; ".join(problems))
    ids = {}
    for row in records:
        key = row["run_id"], row["trial_id"]
        ids.setdefault(key, []).append(row["attempt"])
    if any(sorted(seq) != list(range(1,len(seq)+1)) for seq in ids.values()):
        raise ValueError("Missing attempt in trial")
    result = grasp_log.summary(records)
    result["recovered"] = result["with_retries"] - result["first_try"]
    return result
