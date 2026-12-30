from dataclasses import dataclass,asdict
import math


@dataclass(frozen=True)
class Objective:
    gamma: float=.99
    success_bonus: float=10.
    failure_penalty: float=2.
    time_cost_per_second: float=.1

    def dict(self):
        return asdict(self)


def potential(distance,lift,grasp,supported,held_seconds):
    return (.5*math.exp(-30*distance)+.25*bool(grasp)
            +min(max(lift/.03,0),1)*bool(grasp)*(not supported)
            +.25*min(max(held_seconds/.5,0),1))


def transition_reward(previous,next_value,success,terminal,dt,objective=None,remaining_seconds=0):
    cfg=objective or Objective()
    if not (0<=previous<=2.000001 and 0<=next_value<=2.000001 and dt>0 and remaining_seconds>=0):
        raise ValueError('Invalid potential or simulation duration')
    next_value=0. if terminal else next_value
    terms={'potential_previous':previous,'potential_next':next_value,
           'potential_delta':cfg.gamma*next_value-previous,
           'time_cost':-cfg.time_cost_per_second*dt,
           'success_bonus':cfg.success_bonus if success else 0.,
           'failure_penalty':-(cfg.failure_penalty+cfg.time_cost_per_second*remaining_seconds) if terminal and not success else 0.}
    reward=sum(terms[key] for key in ('potential_delta','time_cost','success_bonus','failure_penalty'))
    return reward,terms


def run_physics(advance,sample,tracker,frame_skip,dt):
    for index in range(frame_skip):
        advance()
        height,initial,supported,grasp=sample()
        if tracker.update(height,initial,supported,grasp,dt):
            return True,index+1
    return False,frame_skip
