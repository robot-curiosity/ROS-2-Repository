import numpy as np

CONTRACT_ID='so101-controller-v3.1-29'
FIELDS={'q_rad':[0,6],'estimated_qvel_rad_s':[6,12],'previous_action':[12,16],
        'phase':[16,17],'cartesian_target_m':[17,20],'commanded_hinge_rad':[20,26],
        'target_minus_measured_tcp_m':[26,29]}
OFFSET=np.r_[np.zeros(17),[.25,0,.06],np.zeros(9)]
SCALE=np.r_[np.ones(6),np.full(6,10.),np.ones(5),np.full(3,.1),np.ones(6),np.full(3,.01)]


def encode(q,qvel,previous,phase,target,commanded,measured_tcp):
    values=[np.asarray(v,dtype=float) for v in (q,qvel,previous,target,commanded,measured_tcp)]
    if [v.shape for v in values]!=[(6,),(6,),(4,),(3,),(6,),(3,)]:
        raise ValueError('Incorrect calibrated sensor/controller dimensions')
    q,qvel,previous,target,commanded,tcp=values
    raw=np.r_[q,qvel,previous,phase,target,commanded,target-tcp]
    if raw.shape!=(29,) or not np.isfinite(raw).all() or not 0<=phase<=1 or (np.abs(previous)>1).any():
        raise ValueError('Nonfinite or invalid sensor/controller observation')
    obs=((raw-OFFSET)/SCALE).astype(np.float32)
    if not np.isfinite(obs).all():raise ValueError('Observation outside float32 range')
    return obs
