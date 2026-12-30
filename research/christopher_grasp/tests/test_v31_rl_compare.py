from so101_rl_v31.rl_compare import regressed, better, development_cases, failure_stage


def scores(n,p):return {'nominal':{'successes':n,'episodes':3},'perturbed':{'successes':p,'episodes':12}}


def test_stop_on_regression_in_either_group_and_no_return_selection():
    baseline=scores(3,2)
    assert regressed(scores(0,5),baseline)
    assert regressed(scores(3,1),baseline)
    assert not regressed(scores(3,2),baseline)
    assert not better(scores(3,2),baseline)
    assert better(scores(3,3),baseline)


def test_cases_are_exact_inspected_development_protocol():
    cases=development_cases()
    assert len(cases)==15
    assert sum(c['group']=='nominal' for c in cases)==3
    assert all(sum(abs(v)>0 for v in c['options']['joint_offset_rad'])==1 for c in cases if c['group']=='perturbed')


def test_failure_stage_distinguishes_success_and_first_divergence():
    assert failure_stage({'success':True})=='success'
    assert failure_stage({'success':False,'first_tcp_over_5mm':{'step':12}})=='approach'
    assert failure_stage({'success':False,'first_tcp_over_5mm':{'step':50}})=='descent'


def test_deadline_interrupted_case_is_unscored(monkeypatch,tmp_path):
    import so101_rl_v31.rl_compare as module
    partial={'success':False,'termination':'budget','rows':[],'trajectory_errors':[],
             'peak_approach_tcp_m':0,'peak_descent_tcp_m':0}
    monkeypatch.setattr(module,'rollout',lambda *args,**kwargs:(partial,None,None,None))
    case={'id':'nominal-0','group':'nominal','options':None}
    result=module.evaluate(None,tmp_path,'partial',[case],{'nominal-0':{}},float('inf'))
    assert not result['complete']
    assert result['nominal']['episodes']==0
    assert result['cases']==[]
    assert len(result['unscored_cases'])==1
