"""Pure sensor/controller encoder. No object, contact or simulator dependencies."""
import numpy as np

CONTRACT_ID='so101-proprio-fixed-v3.0-17'
FIELDS={'joint_positions_rad':[0,6],'estimated_joint_velocity_rad_s':[6,12],
        'previous_policy_action':[12,16],'episode_phase':[16,17]}


def encode(q,velocity,previous_action,phase):
    q=np.asarray(q,dtype=float)
    velocity=np.asarray(velocity,dtype=float)
    action=np.asarray(previous_action,dtype=float)
    if q.shape!=(6,) or velocity.shape!=(6,) or action.shape!=(4,):
        raise ValueError('Expected six calibrated joint angles/velocities and four previous actions')
    result=np.r_[q,velocity,action,phase]
    if result.shape!=(17,) or not np.isfinite(result).all() or np.any(np.abs(action)>1) or not 0<=phase<=1:
        raise ValueError('Invalid observation/action/phase')
    result=result.astype(np.float32)
    if not np.isfinite(result).all():
        raise ValueError('Observation exceeds float32 range')
    return result


class EncoderHistory:
    """Need two measured calibrated samples; never fill missing velocity with zero."""
    def __init__(self,calibration_id,max_age=.1,max_gap=.1):
        if not calibration_id:
            raise ValueError('An explicitly verified calibration ID is required')
        self.calibration_id=calibration_id
        self.max_age=max_age
        self.max_gap=max_gap
        self.previous=None

    def observe(self,packet,*,now,previous_action,phase):
        try:
            timestamp=float(packet['timestamp_unix_s'])
            q=np.asarray(packet['joint_positions_rad'],dtype=float)
            calibration=packet['calibration_id']
        except (KeyError,TypeError,ValueError) as exc:
            raise ValueError('Missing/invalid measured encoder packet') from exc
        if calibration!=self.calibration_id or not np.isfinite(timestamp) or not np.isfinite(now) or not -.02<=now-timestamp<=self.max_age:
            raise ValueError('Unverified calibration or stale/future sample')
        encode(q,np.zeros(6),previous_action,phase)  # shape/finite validation, no emitted velocity
        if self.previous is None:
            self.previous=(timestamp,q.copy())
            return None
        old_t,old_q=self.previous
        dt=timestamp-old_t
        if not 0<dt<=self.max_gap:
            self.previous=None
            raise ValueError('Encoder samples not consecutive; acquire two fresh samples')
        result=encode(q,(q-old_q)/dt,previous_action,phase)
        self.previous=(timestamp,q.copy())
        return result
