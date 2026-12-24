import json
import pytest
from so101_rl_v3.training import check_contract, prefer_success
from so101_rl_v3.contract import CONTRACT_ID


def test_never_reinterpret_old_checkpoint(tmp_path):
    (tmp_path/'contract.json').write_text(json.dumps({'contract_id':'v2','actor_dim':29}))
    with pytest.raises(ValueError): check_contract(tmp_path)
    (tmp_path/'contract.json').write_text(json.dumps({'contract_id':CONTRACT_ID,'actor_dim':17}))
    check_contract(tmp_path)


def test_pickup_selection_does_not_replace_bc_on_return_or_tie():
    assert not prefer_success({'episodes':10,'successes':10,'return':999},{'episodes':10,'successes':10,'return':0})
    assert not prefer_success({'episodes':9,'successes':9},{'episodes':10,'successes':0})
    assert prefer_success({'episodes':10,'successes':9},{'episodes':10,'successes':8})


def test_phase_end_result_can_replace_weaker_scheduled_checkpoint(tmp_path):
    from so101_rl_v3.training import consider_best
    current={'episodes':10,'successes':8}
    candidate={'episodes':10,'successes':10}
    selected=consider_best(tmp_path,tmp_path/'phase-end',candidate,current)
    assert selected==candidate
    assert json.loads((tmp_path/'best.json').read_text())['checkpoint']==str((tmp_path/'phase-end').resolve())


def test_clone_records_actual_updates_and_expired_budget():
    import numpy as np
    import torch
    from types import SimpleNamespace
    from so101_rl_v3.training import clone_counted
    class Actor(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.linear=torch.nn.Linear(17,4)
            self.log_std=torch.nn.Linear(17,4)
        def forward(self,obs,deterministic=True):
            return self.linear(obs)
    model=SimpleNamespace(actor=Actor(),device='cpu')
    obs=np.zeros((2,17),dtype=np.float32)
    acts=np.zeros((2,4),dtype=np.float32)
    assert clone_counted(model,obs,acts,5,0)==(None,0)
    loss,executed=clone_counted(model,obs,acts,2,float('inf'))
    assert loss is not None and executed==2
