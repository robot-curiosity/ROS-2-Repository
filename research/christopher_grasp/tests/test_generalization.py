import numpy as np
import pytest
from so101_rl.generalization import OffsetEnv, candidates, assert_safe_seeds
from so101_rl.env import PickupEnv
from so101_rl.config import TaskConfig


def test_offset_changes_object_position_without_moving_arm_start():
    original=PickupEnv(TaskConfig(position_jitter=0))
    original.reset(seed=123)
    shifted=OffsetEnv({123:(.02,-.01)})
    shifted.reset(seed=123)
    np.testing.assert_allclose(shifted.obj-original.obj,[.02,-.01,0],atol=1e-8)
    np.testing.assert_allclose(shifted.data.qpos[:6],original.data.qpos[:6],atol=1e-9)
    assert shifted.cfg.object_x==.25 and shifted.cfg.object_y==0
    original.close()
    shifted.close()


def test_offset_bands_exclude_easier_inner_square_and_reserved_seeds():
    rows=candidates(10)
    assert len(rows)==30
    for row in rows:
        radius=max(abs(v) for v in row['offset_m'])
        assert row['inner_m']<radius<=row['outer_m']
        assert row['seed'] not in range(20000,20100)
    assert rows==candidates(10)
    with pytest.raises(ValueError,match='reserved'):
        assert_safe_seeds([20007])
