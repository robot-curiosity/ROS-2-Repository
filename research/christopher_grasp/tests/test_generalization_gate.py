import json
import pytest
from so101_rl.generalization import evaluate_after_original


def test_generalization_cannot_evaluate_policy_while_training(tmp_path):
    (tmp_path/'status.json').write_text(json.dumps({'state':'training'}))
    with pytest.raises(RuntimeError,match='not complete'):
        evaluate_after_original(tmp_path,tmp_path/'absent-plan.json',tmp_path/'new-results')
    assert not (tmp_path/'new-results').exists()


def test_incomplete_original_final_test_blocks_generalization(tmp_path):
    (tmp_path/'status.json').write_text(json.dumps({'state':'complete'}))
    directory=tmp_path/'final_evaluation'
    directory.mkdir()
    (directory/'results.json').write_text(json.dumps({'policies':{name:{'episodes':99} for name in ('procedural','random','trained')}}))
    with pytest.raises(RuntimeError,match='incomplete'):
        evaluate_after_original(tmp_path,tmp_path/'absent-plan.json',tmp_path/'new-results')
    assert not (tmp_path/'new-results').exists()


def test_reward_audit_hold_blocks_even_before_reading_run_state(tmp_path):
    (tmp_path/'REWARD_AUDIT_HOLD').write_text('hold')
    with pytest.raises(RuntimeError,match='audit hold'):
        evaluate_after_original(tmp_path,tmp_path/'absent-plan.json',tmp_path/'new-results')
    assert not (tmp_path/'new-results').exists()
