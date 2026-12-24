import pytest
from so101_rl.shadow import shadow_observation


def test_missing_real_measurements_cannot_be_silently_fabricated():
    observation,result=shadow_observation({'joint_positions_rad':[0]*6})
    assert observation is None
    assert 'object_position_base_m' in result['missing']
    assert not result['calibration_verified']
