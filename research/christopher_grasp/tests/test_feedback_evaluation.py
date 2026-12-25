import time
import numpy as np
from so101_feedback.evaluate import run_case


def test_command_disturbance_array_is_supported_and_recovers():
    case={'id':'test','group':'test','options':None}
    result=run_case(case,time.time()+30,disturbance=np.array([.002,0,0]))
    assert result['success'] and result['zero_residual_exact']


def test_nonzero_stress_scores_its_own_environment_and_norm_bounds():
    from so101_feedback.evaluate import run_residual_case
    case={'id':'residual-test','group':'test','options':None}
    result=run_residual_case(case,time.time()+30,np.ones(3))
    assert not result['baseline_metrics_mixed']
    assert result['max_offset_norm_m']<=.0005+1e-12
    assert result['max_offset_change_norm_m']<=.0001+1e-12
    assert result['success']==result['rows'][-1]['post']['info']['is_success']
