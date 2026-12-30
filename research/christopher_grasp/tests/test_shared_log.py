"""Synthetic protocol fixtures only. No robot or experiment data."""
import json
import pytest
from shared_log import arm_xyz, attempt_line, counts


def fixture(**changes):
    fields = dict(
        run_id="fixture", trial_id="A", attempt=1, engine="fixture",
        time_utc="2026-01-01T00:00:00Z", code_commit="fixture",
        planner={"name":"fixture","version":"1"},
        setup={"arm_base_height_m":0., "gripper_torque_fraction":0.5},
        object_info=dict(type="other",orientation="unknown",size_m=None,
                         mass_kg=None,true_xyz_m=None,true_yaw_rad=None),
        estimate=dict(xyz_m=None,yaw_rad=None,error_model="unknown",
                      error_sigma_m=None,frames_averaged=None),
        attempted=True, shared_success=False, failure="missed",
    )
    return attempt_line(**dict(fields, **changes))


def test_frame():
    assert arm_xyz([.365, .01, .012], [.115, 0, .2155]) == pytest.approx([.25,.01,-.2035])
    assert arm_xyz(None,[0,0,0]) is None


def test_retries_and_rejections():
    retry = fixture(attempt=2,shared_success=True,failure=None,max_rise_m=.101,hold_s=2.)
    rejected = fixture(trial_id="B",attempted=False,failure="unreachable")
    assert json.loads(rejected)["result"]["max_rise_m"] is None
    assert counts([fixture(),retry,rejected]) == dict(trials=2,first_try=0,with_retries=1,recovered=1)
    with pytest.raises(ValueError):
        counts([retry])
    with pytest.raises(ValueError):
        counts([fixture(),fixture()])


def test_no_legacy_reinterpretation():
    with pytest.raises(ValueError):
        fixture(shared_success=None)
    with pytest.raises(ValueError):
        fixture(shared_success=True,failure=None,max_rise_m=.03,hold_s=.5)
    with pytest.raises(ValueError):
        fixture(attempted=False,shared_success=True,failure=None,max_rise_m=.11,hold_s=2.)
