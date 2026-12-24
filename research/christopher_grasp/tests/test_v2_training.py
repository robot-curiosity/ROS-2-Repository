import pytest
import json
from so101_rl_v2.training import prefer_pickup, objective_violation, select, validation_due


def test_selection_uses_only_pickups_and_retains_earlier_checkpoint_on_ties():
    assert prefer_pickup({'successes':8,'episodes':10,'mean_return':-10},{'successes':7,'episodes':10,'mean_return':999})
    assert not prefer_pickup({'successes':7,'episodes':10,'mean_return':999},{'successes':7,'episodes':10,'mean_return':-10})
    assert not prefer_pickup({'successes':9,'episodes':9,'mean_return':999},{'successes':7,'episodes':10})


def test_monitor_rejects_false_success_and_positive_failure_income():
    info={'is_success':False,'held_seconds':0.,'lift_m':.05,'grasp_contact':True,'table_support':False}
    assert objective_violation(info,True,1.)
    assert objective_violation(dict(info,is_success=True,held_seconds=.4),True,9.)
    assert objective_violation(dict(info,is_success=True,held_seconds=.5,table_support=True),True,9.)
    assert objective_violation(dict(info,is_success=True,held_seconds=.5),True,9.) is None


def test_initialization_cannot_be_selected_as_post_sac(tmp_path):
    checkpoint=tmp_path/'initial'
    checkpoint.mkdir()
    (checkpoint/'metadata.json').write_text(json.dumps({'updates':0}))
    result={'episodes':10,'successes':10}
    select(tmp_path,checkpoint,result)
    assert not (tmp_path/'best_sac.json').exists()
    select(tmp_path,checkpoint,result,'best_overall.json')
    assert (tmp_path/'best_overall.json').exists()


def test_published_checkpoint_without_complete_validation_is_due(tmp_path):
    checkpoint=tmp_path/'periodic'
    checkpoint.mkdir()
    assert validation_due(tmp_path,checkpoint)
    directory=tmp_path/'validated'
    directory.mkdir()
    (directory/'periodic.json').write_text(json.dumps({'episodes':9,'successes':9}))
    assert validation_due(tmp_path,checkpoint)
    (directory/'periodic.json').write_text(json.dumps({'episodes':10,'successes':9}))
    assert not validation_due(tmp_path,checkpoint)
