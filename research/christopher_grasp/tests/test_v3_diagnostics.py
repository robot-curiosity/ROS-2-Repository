import numpy as np
from so101_rl_v3.diagnostics import compare_rows, stage, hidden_state_probe


def row(step,target=(0,0,0),ee=(0,0,0),jaw=0,action=(0,0,0,0)):
    return {'step':step,'phase':step/300,'target':list(target),'ee':list(ee),
            'q':[0,0,0,0,0,jaw],'action':list(action)}


def test_first_divergence_uses_predeclared_trajectory_thresholds():
    expert=[row(0),row(1),row(2)]
    bc=[row(0,action=(.2,0,0,0)),row(1,target=(.006,0,0)),row(2,ee=(.1,0,0))]
    result=compare_rows(expert,bc)
    assert result['first_action_error']['step']==0
    assert result['first_trajectory_error']['step']==1
    assert result['first_trajectory_error']['stage']=='approach'
    assert result['per_step'][1]['target_error_m']==.006


def test_stage_boundaries_match_expert_control_clock():
    assert [stage(i) for i in (0,25,90,190)]==['approach','descent','closure','lift']


def test_omitted_controller_command_is_a_real_observation_alias():
    result=hidden_state_probe()
    assert result['actor_observation_unchanged']
    assert result['arm_ctrl_observation_unchanged']
    assert abs(result['expert_before'][0]-result['expert_after'][0])>1


def test_hybrid_probe_is_deterministic_and_changes_only_selected_component():
    from so101_rl_v3.diagnostics import RecordedComponent
    class Fake:
        def predict(self,obs,deterministic=True):
            assert deterministic
            return np.array([.1,.2,.3,.4]),None
    actions=np.array([[1,0,-1,-1],[0,1,0,1]])
    obs=np.zeros(17); obs[-1]=1/300
    xyz=RecordedComponent(Fake(),actions,'XYZ')
    np.testing.assert_allclose(xyz.predict(obs)[0],[0,1,0,.4])
    np.testing.assert_array_equal(xyz.predict(obs)[0],xyz.predict(obs)[0])
    grip=RecordedComponent(Fake(),actions,'gripper')
    np.testing.assert_allclose(grip.predict(obs)[0],[.1,.2,.3,1])
