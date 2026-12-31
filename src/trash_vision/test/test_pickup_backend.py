"""The arm node's backend on Christopher's motor code (simulated servos)."""
import copy
from pathlib import Path
import tomllib

import pytest

from trash_vision import pickup_backend as pb

SO101 = Path(__file__).resolve().parents[3] / 'so101_pickup'
NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex',
         'wrist_roll']


def _calibration(joints, validated=True):
    return joints.ArmCalibration(
        {n: joints.JointCal(n, i + 1, 2048, 1, 600, 3500, validated)
         for i, n in enumerate(NAMES)},
        joints.GripperCal(6, 2040, 3300, validated), 'test', '')


@pytest.fixture
def parts():
    arm_io, joints = pb.load_package(SO101)
    cal = _calibration(joints)
    io = arm_io.SimIO({n: i + 1 for i, n in enumerate(NAMES + ['gripper'])},
                      dict.fromkeys(NAMES + ['gripper'], 2048), tau_s=0.0)
    io.engage()
    return io, cal, joints


def test_write_then_read_gives_the_same_pose(parts):
    io, cal, _ = parts
    arm = pb.PickupBackend(io, cal)
    pose = [10.0, -40.0, 45.0, 5.0, -90.0, 60.0]
    arm.write(pose)
    assert arm.read() == pytest.approx(pose, abs=0.2)


def test_a_pose_outside_the_calibrated_range_is_refused(parts):
    io, cal, _ = parts
    with pytest.raises(RuntimeError, match='outside soft limits'):
        pb.PickupBackend(io, cal).write([170.0, 0, 0, 0, 0, 0])
    assert io.log == []


class Bus:
    def __init__(self, temps=(30,), status=0):
        self.temps, self.status, self.n = list(temps), status, 0

    def read(self, servo, address, length):
        temp = self.temps[min(self.n, len(self.temps) - 1)]
        self.n += 1
        return bytes([0, 0, 124, temp, 0, self.status, 0, 0, 0, 0, 0])


def test_one_false_temperature_passes_but_real_heat_and_faults_stop(parts):
    io, cal, _ = parts
    home = [0.0] * 5 + [50.0]
    arm = pb.PickupBackend(io, cal, Bus([30, 74, 30]))
    for _ in range(20):
        arm.write(home)
    arm = pb.PickupBackend(io, cal, Bus([60]))
    with pytest.raises(RuntimeError, match='60 C'):
        for _ in range(20):
            arm.write(home)
    with pytest.raises(RuntimeError, match='fault'):
        pb.PickupBackend(io, cal, Bus(status=0x04)).write(home)


def test_the_operators_checks_are_required(parts):
    _, cal, joints = parts
    with open(SO101 / 'config' / 'settings.toml', 'rb') as fh:
        shipped = tomllib.load(fh)
    assert len(pb.refusals(shipped, cal)) == 4        # nothing is unlocked
    ready = copy.deepcopy(shipped)
    ready['physical'] = dict.fromkeys(ready['physical'], True)
    assert pb.refusals(ready, cal) == []
    assert 'not validated' in pb.refusals(
        ready, _calibration(joints, validated=False))[0]
    assert pb.refusals(ready, None)


def test_wrong_folder_says_so(tmp_path):
    with pytest.raises(RuntimeError, match='no so101_pickup'):
        pb.load_package(tmp_path)
