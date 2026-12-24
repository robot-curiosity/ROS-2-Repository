"""grasp_bench v2: contacts, geometry and the gripper-hold fix (SIM ONLY)."""
import mujoco
import numpy as np
import pytest

from grasp_bench import objects as ob
from grasp_bench import scene

needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')

SQUEEZE_XML = """
<mujoco><option timestep="0.002" cone="elliptic" impratio="10"/>
<worldbody>
 <body name="pad_l" pos="0 -0.0155 0"><joint name="jl" type="slide" axis="0 1 0"/>
  <geom type="box" size="0.02 0.005 0.02" friction="0 0.004 0.0002" mass="0.05"/></body>
 <body name="pad_r" pos="0 0.0155 0"><joint name="jr" type="slide" axis="0 1 0"/>
  <geom type="box" size="0.02 0.005 0.02" friction="0 0.004 0.0002" mass="0.05"/></body>
 <body name="obj" pos="0 0 0"><freejoint/>
  <geom name="obj" type="box" size="0.012 0.0105 0.012" mass="0.0135" friction="0.8 0.004 0.0002"/></body>
</worldbody>
<actuator><motor joint="jl" gear="1" ctrllimited="false"/><motor joint="jr" gear="1" ctrllimited="false"/></actuator>
</mujoco>
"""


def squeeze_overlap_mm(timeconst=None, timestep=0.002):
    """Largest overlap (mm) of a 13.5 g object squeezed by 10 N per side."""
    model = mujoco.MjModel.from_xml_string(SQUEEZE_XML)
    model.opt.timestep = timestep
    if timeconst is None:
        timeconst = scene.CONTACT_SOLREF[0]
    scene.set_contacts(model, timeconst)
    data = mujoco.MjData(model)
    data.ctrl[:] = [10.0, -10.0]
    worst = 0.0
    for _ in range(int(1.0 / timestep)):
        mujoco.mj_step(model, data)
        for i in range(data.ncon):
            worst = max(worst, -float(data.contact[i].dist))
    return worst * 1000.0


def test_light_object_squeezed_with_10_n_overlaps_less_than_1_mm():
    assert squeeze_overlap_mm() < 1.0


def test_twice_the_stiffness_overlaps_less_still():
    base = squeeze_overlap_mm()
    stiff = squeeze_overlap_mm(scene.CONTACT_SOLREF[0] / 2.0, 0.001)
    assert stiff <= base + 0.05


def test_v1_default_contacts_were_too_soft():
    """Why v2 exists: MuJoCo's default (0.02 s) sinks into a light object."""
    model = mujoco.MjModel.from_xml_string(SQUEEZE_XML)
    data = mujoco.MjData(model)
    data.ctrl[:] = [10.0, -10.0]
    worst = 0.0
    for _ in range(500):
        mujoco.mj_step(model, data)
        for i in range(data.ncon):
            worst = max(worst, -float(data.contact[i].dist))
    assert worst * 1000.0 > squeeze_overlap_mm()


def test_geometry_comes_from_the_geometry_sheet():
    assert scene.MOUNT == (0.267, 0.0, 0.2005)
    assert scene.SHELF_HALF == (0.0575, 0.062)     # 0.115 deep x 0.124 wide


@needs_model
def test_build_reads_the_mount_at_call_time(monkeypatch):
    ep = ob.sample_episode(1000, 'can_lying', 0)
    monkeypatch.setattr(scene, 'MOUNT', (0.30, 0.0, 0.21))
    model = scene.build(ep)
    assert model.body('base').pos[0] == pytest.approx(0.30)
    assert model.body('base').pos[2] == pytest.approx(0.21)


@needs_model
def test_ik_follows_the_current_mount(monkeypatch):
    from grasp_bench import ik
    q = ik.solve([0.40, 0.0, 0.03], 90, 0)
    assert q is not None
    monkeypatch.setattr(scene, 'MOUNT', (0.115, 0.0, 0.2155))
    # old mount: 0.40 m is 0.285 m from the base, so the same target needs a
    # different arm pose (the v1 cache would have returned the first model)
    q_old = ik.solve([0.40, 0.0, 0.03], 90, 0)
    pos, _, _ = ik.frame(q_old)
    assert pos[0] == pytest.approx(0.40, abs=0.01)
    assert q_old is None or abs(q_old[1] - q[1]) > 1.0


@needs_model
def test_contacts_are_applied_to_every_geom():
    model = scene.build(ob.sample_episode(1000, 'can_lying', 0))
    assert np.allclose(model.geom_solref, scene.CONTACT_SOLREF)
    assert model.opt.timestep <= scene.CONTACT_SOLREF[0] / 2.0 + 1e-12
    stiff = scene.build(ob.sample_episode(1000, 'can_lying', 0), contact_scale=2.0)
    assert stiff.geom_solref[0][0] == pytest.approx(0.002)
    assert stiff.opt.timestep == pytest.approx(0.001)


@needs_model
def test_a_move_starts_from_the_commanded_gripper_not_the_measured_one():
    from dev_snapshot import arm_logic as al
    from grasp_bench import scripted as sc
    from grasp_bench import sim as gs
    ep = ob.sample_episode(1000, 'can_lying', 0)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    sim.write([0, 0, 0, 0, 0, 0.0])           # commanded fully closed
    sim.data.qpos[sim.jadr[5]] = np.radians(scene.gripper_deg(40.0))
    assert sim.read()[5] == pytest.approx(40.0, abs=0.5)    # jaws stalled
    assert sim.last_command()[5] == pytest.approx(0.0, abs=1e-6)
    sc.Scripted._move(sim, [0, 0, 0, 0, 0, 0.0], grip=0.0)
    assert sim.last_command()[5] == pytest.approx(0.0, abs=1e-6)
    # the command never jumped up to the measured 40
    sim.write([0, 0, 0, 0, 0, 0.0])
    sc.Scripted._move(sim, [10, 0, 0, 0, 0, 0])   # grip=None: keep command
    assert sim.last_command()[5] == pytest.approx(0.0, abs=1e-6)
