import json
import pytest
from so101_rl_v31.repair import check_contract, rank
from so101_rl_v31.contract import CONTRACT_ID,OFFSET,SCALE,FIELDS


def test_same_dimension_old_v2_checkpoint_is_still_incompatible(tmp_path):
    (tmp_path/'contract.json').write_text(json.dumps({'contract_id':'v2','actor_dim':29}))
    with pytest.raises(ValueError):check_contract(tmp_path)
    (tmp_path/'contract.json').write_text(json.dumps({'contract_id':CONTRACT_ID,'actor_dim':29,
        'fields':FIELDS,'normalization_offset':OFFSET.tolist(),'normalization_scale':SCALE.tolist()}))
    check_contract(tmp_path)


def test_normalization_mismatch_rejected_before_loading_model(tmp_path):
    record={'contract_id':CONTRACT_ID,'actor_dim':29,'fields':FIELDS,
            'normalization_offset':OFFSET.tolist(),'normalization_scale':(SCALE*2).tolist()}
    (tmp_path/'contract.json').write_text(json.dumps(record))
    with pytest.raises(ValueError):check_contract(tmp_path)


def test_selection_prioritizes_pickup_and_peak_trajectory_not_mean_loss():
    fail={'success':False,'peak_early_tcp_m':0,'early_action_rmse':[0]*4,'loss':0}
    success={'success':True,'peak_early_tcp_m':.003,'early_action_rmse':[.01]*4,'loss':99}
    assert rank(success)>rank(fail)
    assert rank(dict(success,peak_early_tcp_m=.002))>rank(success)


def test_budget_interruption_cannot_win_using_missing_trajectory_errors():
    complete={'success':False,'termination':'timeout','peak_early_tcp_m':.02,'early_action_rmse':[.2]*4}
    incomplete={'success':False,'termination':'budget','peak_early_tcp_m':0,'early_action_rmse':[0]*4}
    assert rank(incomplete)<rank(complete)
