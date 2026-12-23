"""The pinned SO-101 model loads and has the joints the grasp benchmark needs."""
from pathlib import Path

import pytest

SCENE = Path(__file__).parents[1] / 'models/SO-ARM100/Simulation/SO101/scene.xml'


@pytest.mark.skipif(not SCENE.exists(), reason='run research/fetch_models.sh first')
def test_model_loads():
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    assert model.nu == 6
    names = [model.actuator(i).name for i in range(model.nu)]
    assert names[-1] == 'gripper'
