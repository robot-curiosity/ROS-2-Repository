import numpy as np
import pytest
from so101_feedback.controller import FixedPlacement,Packet,FixedController,BoundedResidual


def packet(t=0,target=(.25,0,.098)):
    return Packet(t,np.zeros(6),np.zeros(6),np.array(target,float),np.array(target,float),'model-test')


def test_fixed_controller_uses_only_explicit_packet_and_task_geometry():
    c=FixedController(FixedPlacement(),calibration_id='model-test')
    c.reset(packet(),now=0)
    a,meta=c.action(packet(),now=0)
    np.testing.assert_allclose(a,[0,0,-1,1])
    assert meta['goal_m']==[.25,0,.082]
    a,_=c.action(packet(.1,target=(.251,0,.082)),now=.1)
    assert a[0]==-.25 and a[2]==0
    a,_=c.action(packet(1.8,target=(.25,0,.022)),now=1.8)
    assert a[3]==-1


def test_missing_or_stale_calibration_fails_closed():
    c=FixedController(FixedPlacement(),calibration_id='model-test');c.reset(packet(),now=0)
    with pytest.raises(ValueError):c.action(packet(.1),now=.4)
    bad=packet(.5);bad.calibration_id='unknown'
    with pytest.raises(ValueError):c.action(bad,now=.5)


def test_zero_residual_exact_and_offset_cannot_accumulate_indefinitely():
    c=FixedController(FixedPlacement(),calibration_id='model-test');c.reset(packet(),now=0)
    wrapper=BoundedResidual(c)
    a,_=wrapper.action(packet(),now=0,residual=[0,0,0])
    np.testing.assert_array_equal(a,[0,0,-1,1])
    for i in range(1,100):wrapper.action(packet(i*.02),now=i*.02,residual=[1,1,1])
    assert np.max(abs(wrapper.offset))<=.0005
    assert np.linalg.norm(wrapper.offset)<=.0005+1e-12
    with pytest.raises(ValueError):wrapper.action(packet(2.),now=2.,residual=[np.nan,0,0])


def test_duplicate_sensor_sample_and_too_fast_control_tick_are_rejected():
    c=FixedController(FixedPlacement(),calibration_id='model-test');c.reset(packet(),now=0)
    c.action(packet(),now=0)
    with pytest.raises(ValueError):c.action(packet(),now=.02)
    with pytest.raises(ValueError):c.action(packet(.005),now=.005)
