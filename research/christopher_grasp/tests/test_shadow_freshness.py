import numpy as np
import pytest
from so101_rl.shadow import shadow_observation,checked_action


def packet():
    # Synthetic software fixture only; never a source of physical observations.
    return {'joint_positions_rad':[0]*6,'joint_velocities_rad_s':[0]*6,
            'object_position_base_m':[.25,0,.012],'pinch_position_base_m':[.25,0,.1],
            'target_position_base_m':[.25,0,.1],'initial_object_z_m':.012,
            'held_seconds':0.,'supported':True,'bilateral_contact':False,
            'episode_fraction':0.,'object_velocity_base_m_s':[0]*3,
            'calibration_verified':True,'timestamp_unix_s':1000.}


def test_shadow_refuses_stale_future_and_untimestamped_inputs():
    assert shadow_observation(packet(),now=1000.05)[0] is not None
    assert shadow_observation(packet(),now=1001.)[0] is None
    assert shadow_observation(packet(),now=999.)[0] is None
    missing=packet()
    del missing['timestamp_unix_s']
    assert shadow_observation(missing,now=1000.)[0] is None


def test_invalid_policy_actions_are_rejected_not_silently_forwarded():
    for value in ([0,0,float('nan'),0],[0,0,2,0],[0]*5):
        with pytest.raises(ValueError): checked_action(value)
    np.testing.assert_array_equal(checked_action([0,0,1,-1]),[0,0,1,-1])
