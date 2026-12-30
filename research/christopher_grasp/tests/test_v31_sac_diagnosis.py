import numpy as np
import torch
from so101_rl_v31.sac_diagnosis import discounted_returns,gaussian_kl,reject,DiagnosticSAC


def test_discounted_physical_return_is_not_undiscounted_reward():
    np.testing.assert_allclose(discounted_returns([1,2,3],.5),[2.75,3.5,3])


def test_frozen_distribution_anchor_zero_at_reference_positive_on_drift():
    mu=torch.zeros(3,4,requires_grad=True);ls=torch.full((3,4),-3.,requires_grad=True)
    assert gaussian_kl(mu,ls,mu.detach(),ls.detach()).item()==0
    assert gaussian_kl(mu+.1,ls,mu.detach(),ls.detach()).item()>0


def test_candidate_rejection_respects_nominal_and_perturbed_counts():
    def s(n,p):return {'nominal':{'successes':n},'perturbed':{'successes':p}}
    assert reject(s(0,2),s(3,2))
    assert not reject(s(3,2),s(3,2))
    assert not reject(s(2,3),s(3,2))


def test_actor_lr_factor_does_not_change_critic_or_entropy_lr(monkeypatch):
    from types import SimpleNamespace
    from so101_rl.learner import DemonstrationSAC
    def base(self,optimizers):
        for opt in optimizers:
            for group in opt.param_groups:group['lr']=.0003
    monkeypatch.setattr(DemonstrationSAC,'_update_learning_rate',base)
    model=DiagnosticSAC.__new__(DiagnosticSAC)
    def opt():return torch.optim.Adam([torch.nn.Parameter(torch.zeros(1))],lr=.1)
    model.actor=SimpleNamespace(optimizer=opt());critic=opt();entropy=opt();model.actor_lr_factor=.1
    model._update_learning_rate([model.actor.optimizer,critic,entropy])
    assert abs(model.actor.optimizer.param_groups[0]['lr']-.00003)<1e-12
    assert critic.param_groups[0]['lr']==entropy.param_groups[0]['lr']==.0003


def test_loading_audit_artifact_does_not_change_training_rng(monkeypatch):
    import random
    import so101_rl_v31.sac_diagnosis as module
    def load(*args,**kwargs):
        random.seed(99);np.random.seed(99);torch.manual_seed(99)
        return 'loaded'
    monkeypatch.setattr(module.SAC,'load',load)
    random.seed(42);np.random.seed(42);torch.manual_seed(42)
    before=(random.getstate(),np.random.get_state(),torch.get_rng_state().clone())
    assert module.load_audit_model('saved-model')=='loaded'
    assert random.getstate()==before[0]
    np.testing.assert_array_equal(np.random.get_state()[1],before[1][1])
    assert torch.equal(torch.get_rng_state(),before[2])
