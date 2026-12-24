"""NumPy-only controller with an explicit physically sourced input boundary."""
from dataclasses import dataclass
import numpy as np

BASELINE_ID='so101-fixed-placement-feedback-v1.0'
RESIDUAL_ID='so101-fixed-placement-residual-v1.0'


@dataclass(frozen=True)
class FixedPlacement:
    object_center_m:tuple=(.25,0.,.012)
    control_period_s:float=.02
    cartesian_increment_m:float=.004
    horizon_s:float=6.

    def reference(self,elapsed):
        # Declared setup/task geometry, NOT the object's later measured position.
        z_offset=.07 if elapsed+1e-9<.5 else (.010 if elapsed+1e-9<3.8 else .09)
        goal=np.asarray(self.object_center_m,float)+[0,0,z_offset]
        grip=1. if elapsed+1e-9<1.8 else -1.
        stage='approach' if elapsed+1e-9<.5 else ('descent' if elapsed+1e-9<1.8 else ('closure' if elapsed+1e-9<3.8 else 'lift'))
        return goal,grip,stage


@dataclass
class Packet:
    timestamp_s:float
    joint_position_rad:np.ndarray
    commanded_joint_rad:np.ndarray
    cartesian_target_m:np.ndarray
    fk_tcp_m:np.ndarray
    calibration_id:str


class FixedController:
    def __init__(self,placement=None,*,calibration_id,max_age_s=.1,max_arm_tracking_rad=.21,max_tcp_tracking_m=.04):
        if not calibration_id:raise ValueError('Verified calibration identifier required')
        self.placement=placement or FixedPlacement()
        self.calibration_id=calibration_id;self.max_age=max_age_s
        self.max_arm_tracking=max_arm_tracking_rad;self.max_tcp_tracking=max_tcp_tracking_m
        self.start=None;self.last_timestamp=None;self.last_consumed=None;self.last_action_now=None

    def _validate(self,packet,now):
        vectors=[np.asarray(v,float) for v in (packet.joint_position_rad,packet.commanded_joint_rad,
                                             packet.cartesian_target_m,packet.fk_tcp_m)]
        if [v.shape for v in vectors]!=[(6,),(6,),(3,),(3,)]:raise ValueError('Invalid sensor/controller dimensions')
        if not all(np.isfinite(v).all() for v in vectors) or not np.isfinite([packet.timestamp_s,now]).all():
            raise ValueError('Missing/nonfinite sensor/controller state')
        if packet.calibration_id!=self.calibration_id or not -.02<=now-packet.timestamp_s<=self.max_age:
            raise ValueError('Unverified calibration or stale/future encoder packet')
        if self.last_timestamp is not None and packet.timestamp_s<self.last_timestamp:
            raise ValueError('Encoder timestamp moved backwards')
        if self.last_consumed is not None and packet.timestamp_s<=self.last_consumed:
            raise ValueError('Encoder sample already consumed')
        if self.last_action_now is not None and now-self.last_action_now<self.placement.control_period_s-1e-6:
            raise ValueError('Control proposal exceeds configured cadence')
        q,cmd,target,tcp=vectors
        if np.max(abs(q[:5]-cmd[:5]))>self.max_arm_tracking or np.linalg.norm(target-tcp)>self.max_tcp_tracking:
            raise ValueError('Tracking guard exceeded; no new motion proposal')
        return q,cmd,target,tcp

    def reset(self,packet,*,now):
        self.start=None;self.last_timestamp=None;self.last_consumed=None;self.last_action_now=None;self._validate(packet,now)
        self.start=float(now);self.last_timestamp=float(packet.timestamp_s)

    def action(self,packet,*,now,waypoint_offset_m=None):
        _,_,target,tcp=self._validate(packet,now)
        if self.start is None or now<self.start:raise ValueError('Explicit controller reset required')
        elapsed=float(now-self.start)
        goal,grip,stage=self.placement.reference(elapsed)
        offset=np.zeros(3) if waypoint_offset_m is None else np.asarray(waypoint_offset_m,float)
        if offset.shape!=(3,) or not np.isfinite(offset).all():raise ValueError('Invalid software waypoint offset')
        goal=goal+offset
        if (goal<[.13,-.10,.01]).any() or (goal>[.34,.10,.23]).any():raise ValueError('Reference outside configured workspace box; box is not a reachability guarantee')
        delta=np.clip((goal-target)/self.placement.cartesian_increment_m,-1,1)
        if elapsed>=self.placement.horizon_s:
            delta=np.zeros(3);grip=-1.;stage='timeout_hold'
        self.last_timestamp=float(packet.timestamp_s)
        self.last_consumed=float(packet.timestamp_s);self.last_action_now=float(now)
        return np.r_[delta,grip].astype(np.float32),{'baseline_id':BASELINE_ID,'goal_m':goal.tolist(),
                'elapsed_s':elapsed,'stage':stage,'tracking_error_m':float(np.linalg.norm(target-tcp)),
                'object_feedback_used':False,'grasp_success_known':False}


class BoundedResidual:
    """Absolute waypoint offset, not accumulated residual action increments."""
    def __init__(self,baseline,limit_m=.0005,max_change_m=.0001):
        self.baseline=baseline;self.limit=float(limit_m);self.slew=float(max_change_m);self.offset=np.zeros(3)
        if self.limit<=0 or self.slew<=0:raise ValueError('Positive explicit residual bounds required')

    def reset(self):self.offset=np.zeros(3)

    def action(self,packet,*,now,residual):
        r=np.asarray(residual,float)
        if r.shape!=(3,) or not np.isfinite(r).all() or (np.abs(r)>1).any():raise ValueError('Residual must be3 finite bounded floats')
        requested=r*self.limit
        norm=float(np.linalg.norm(requested))
        if norm>self.limit:requested*=self.limit/norm
        change=requested-self.offset;norm=float(np.linalg.norm(change))
        if norm>self.slew:change*=self.slew/norm
        proposed=self.offset+change
        norm=float(np.linalg.norm(proposed))
        if norm>self.limit:proposed*=self.limit/norm
        act,meta=self.baseline.action(packet,now=now,waypoint_offset_m=proposed)
        self.offset=proposed
        return act,dict(meta,residual_id=RESIDUAL_ID,offset_m=self.offset.tolist(),
                        residual_gripper_control=False)
