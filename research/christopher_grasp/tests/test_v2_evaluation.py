import pytest
import hashlib,json
from so101_rl_v2.evaluation import final_seed_permission,matched
from so101_rl_v2.evaluation import verify_final_evidence


def test_reserved_final_seeds_cannot_be_opened_without_frozen_selection(tmp_path):
    with pytest.raises(RuntimeError,match='Reserved final'):
        final_seed_permission(range(20000,20100),tmp_path)
    final_seed_permission(range(10000,10010),tmp_path)


def test_partial_final_counts_only_identical_completed_seeds():
    def row(seed,success):
        return {'seed':seed,'success':success,'return_v2':1.,'components':dict.fromkeys(('potential_delta','time_cost','success_bonus','failure_penalty'),0.),'termination':'success' if success else 'timeout'}
    result,seeds=matched({'a':[row(1,True),row(2,True)],'b':[row(1,False)]})
    assert seeds==[1]
    assert result['a']['episodes']==result['b']['episodes']==1
    assert result['a']['successes']==1 and result['b']['successes']==0


def test_changed_frozen_model_or_prior_selection_is_rejected_before_evaluation(tmp_path):
    model=tmp_path/'policy.zip'
    model.write_bytes(b'frozen')
    selection={'policies':{'trained_v2':str(model)},'model_sha256':{'trained_v2':hashlib.sha256(b'frozen').hexdigest()}}
    verify_final_evidence(selection,None)
    with pytest.raises(RuntimeError,match='selection'):
        verify_final_evidence(selection,{'selection':{'different':True}})
    model.write_bytes(b'changed')
    with pytest.raises(RuntimeError,match='hash'):
        verify_final_evidence(selection,None)
