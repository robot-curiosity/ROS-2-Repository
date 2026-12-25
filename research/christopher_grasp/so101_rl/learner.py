"""SB3 SAC with optional, explicitly reported demonstration initialization."""
import time
import numpy as np
import torch
from stable_baselines3 import SAC
from .procedural import action


class DemonstrationSAC(SAC):
    """Maintained SB3 SAC updates plus an explicit actor imitation penalty.

    The optimizer pre-hook adds the gradient of lambda*MSE to SB3's actor
    gradient. Critic, target, entropy, replay and rollout code remain SB3's.
    Demonstrations are saved with the model, so resume keeps the same objective.
    """
    def __init__(self,*args,**kwargs):
        self.demo_observations=None
        self.demo_actions=None
        self.imitation_weight=3.0
        self.last_imitation_loss=0.0
        super().__init__(*args,**kwargs)

    def train(self,gradient_steps,batch_size=64):
        hook=None
        if self.demo_observations is not None and self.imitation_weight>0:
            def add_imitation_gradient(optimizer,args,kwargs):
                with torch.enable_grad():
                    indices=np.random.randint(len(self.demo_observations),size=batch_size)
                    obs=torch.as_tensor(self.demo_observations[indices],device=self.device)
                    acts=torch.as_tensor(self.demo_actions[indices],device=self.device)
                    loss=self.imitation_weight*(self.actor(obs,deterministic=True)-acts).square().mean()
                    loss.backward()
                    self.last_imitation_loss=float(loss.detach().cpu())
            hook=self.actor.optimizer.register_step_pre_hook(add_imitation_gradient)
        try:
            super().train(gradient_steps,batch_size)
        finally:
            if hook:
                hook.remove()


def make_model(env,device,seed=42):
    return DemonstrationSAC('MlpPolicy',env,device=device,seed=seed,learning_rate=3e-4,
               buffer_size=50000,learning_starts=1000,batch_size=128,
               train_freq=1,gradient_steps=1,gamma=.99,tau=.005,
               ent_coef='auto_0.01',policy_kwargs={'net_arch':[64,64]},verbose=0)


def demonstrations(model,env,episodes=20,deadline=float('inf')):
    observations,actions=[],[]
    for seed in range(episodes):
        if time.time()>=deadline:
            break
        obs,_=env.reset(seed=seed)
        for _ in range(env.cfg.horizon):
            act=action(env)
            nxt,reward,term,trunc,info=env.step(act)
            observations.append(obs.copy())
            actions.append(act.copy())
            model.replay_buffer.add(obs[None],nxt[None],act[None],np.array([reward]),np.array([term or trunc]),[dict(info,**{'TimeLimit.truncated':trunc and not term})])
            obs=nxt
            if term or trunc:
                break
    return np.asarray(observations),np.asarray(actions)


def behavior_clone(model,observations,actions,updates=5000,deadline=float('inf')):
    model.demo_observations=observations.copy()
    model.demo_actions=actions.copy()
    obs=torch.as_tensor(observations,device=model.device)
    acts=torch.as_tensor(actions,device=model.device)
    optimizer=torch.optim.Adam(model.actor.parameters(),lr=1e-3)
    loss=None
    for _ in range(updates):
        if time.time()>=deadline:
            break
        indices=torch.randint(len(obs),(256,),device=model.device)
        predicted=model.actor(obs[indices],deterministic=True)
        loss=(predicted-acts[indices]).square().mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    # Start SAC exploration close to the demonstrated policy; SAC learns its own
    # entropy afterward. No procedural policy is called during learned rollout.
    with torch.no_grad():
        model.actor.log_std.weight.zero_()
        model.actor.log_std.bias.fill_(-3.)
    return float(loss.detach().cpu())
