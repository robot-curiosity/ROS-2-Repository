import numpy as np
from so101_feedback.uncertainty import UncertainEnv, UncertainResidualEnv
from so101_feedback.simulation import ResidualEnv


def test_nominal_uncertainty_adapter_is_exact_for_whole_pickup():
    a=ResidualEnv(); b=UncertainResidualEnv({})
    try:
        oa,_=a.reset(seed=10000); ob,_=b.reset(seed=10000)
        np.testing.assert_array_equal(oa,ob)
        for _ in range(300):
            oa,r,d,t,i=a.step(np.zeros(3)); ob,br,bd,bt,bi=b.step(np.zeros(3))
            np.testing.assert_array_equal(oa,ob)
            np.testing.assert_array_equal(a.env.data.qpos,b.env.data.qpos)
            assert (r,d,t)==(br,bd,bt)
            if d: break
        assert i['is_success'] and bi['is_success']
    finally: a.close(); b.close()


def test_delayed_actuation_retains_current_host_command_and_applies_old_command():
    e=UncertainEnv({'delay_ticks':2})
    try:
        e.reset(seed=10000); initial=e.data.ctrl.copy()
        e.step(np.array([0,0,-1,-1]))
        np.testing.assert_array_equal(e.last_applied_ctrl,initial)
        assert e.data.ctrl[5]!=initial[5]
        assert len(e.command_queue)==2
    finally: e.close()


def test_properties_really_change_but_placement_and_actor_contract_do_not():
    a=UncertainResidualEnv({}); b=UncertainResidualEnv({'mass_scale':1.4,'friction':.8,'arm_gain':.8})
    try:
        oa,_=a.reset(seed=10000); ob,_=b.reset(seed=10000)
        ma,mb=a.env.model,b.env.model
        assert ob.shape==(35,) and b.action_space.shape==(3,)
        assert b.residual.limit==.0005 and b.residual.slew==.0001
        np.testing.assert_allclose(mb.body('object').mass,ma.body('object').mass*1.4)
        for name in ('object_geom','fixed_pad','moving_pad'):
            assert mb.geom(name).friction[0]==.8
        np.testing.assert_allclose(b.env.obj[:2],[.25,0],atol=1e-12)
        before=b._obs(b.env._obs())
        b.env.data.qpos[6:9]+=.1; b.env.tracker.held_seconds=10
        np.testing.assert_array_equal(before,b._obs(b.env._obs()))
    finally:a.close();b.close()
