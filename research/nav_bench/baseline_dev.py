"""The current ``dev`` behavior as a nav_bench method (the baseline row).

This runs the real ``BehaviorMachine`` and ``SafetyStage`` from the pinned
copy of dev in ``research/dev_snapshot`` (commit in ``DEV_COMMIT``), with the
``behavior`` parameters from the snapshot of ``config/robot.yaml``, fed the
way ``behavior_node`` feeds them: stale sonars read blocked, targets older
than ``target_stale_timeout`` are dropped, the safety stage comes after the
behavior. Nothing in dev is changed. robot.yaml turns the blind approach on.

One adaptation: dev's lawnmower pattern puts the search area's centre on the
odometry origin (the start pose). The benchmark start is not always the arena
centre, so the pose given to the behavior is shifted by the arena centre.
That is a translation only.
"""
from pathlib import Path

import yaml

from nav_bench import interface as itf
from dev_snapshot import behavior_logic as bl
from dev_snapshot import safety_logic as sfl
from dev_snapshot import sonar_scheduler as ss

CONFIG = Path(__file__).resolve().parents[1] / 'dev_snapshot/robot.yaml'


def load_params(path=CONFIG):
    """Behavior and safety parameters as the dev node would declare them."""
    cfg = yaml.safe_load(Path(path).read_text())
    given = cfg['behavior']['ros__parameters']
    params = dict(bl.DEFAULTS)
    params.update(sfl.DEFAULTS)
    params.update({k: v for k, v in given.items() if k in params})
    return params


class DevBaseline(itf.Method):
    """BehaviorMachine plus SafetyStage, driven like behavior_node."""

    def __init__(self, params=None, name='dev_baseline'):
        """``params`` override the yaml values (for variants)."""
        self.name = name
        self.params = load_params()
        if params:
            self.params.update(params)
        self.bm = None
        self.safety = None
        self.shift = (0.0, 0.0)
        self.items_reported = 0

    def reset(self, info, rng):
        """Build a fresh machine; length/width follow the arena."""
        xmin, xmax, ymin, ymax = info.search_area
        p = dict(self.params)
        p['search_area_length'] = float(xmax - xmin)
        p['search_area_width'] = float(ymax - ymin)
        self.shift = ((xmin + xmax) / 2.0, (ymin + ymax) / 2.0)
        self.bm = bl.BehaviorMachine(p)
        self.safety = sfl.SafetyStage(p)

    def step(self, obs):
        """One behavior tick followed by the safety stage."""
        p = self.params
        now = obs.t
        stale = p['sonar_stale_timeout']

        def group(names, missing=float('inf')):
            return ss.apply_staleness(names, obs.sonar, obs.sonar_stamp, now,
                                      stale, missing_value=missing)
        front = group(itf.FRONT)
        rear = group(itf.REAR, 0.0 if p['recover_requires_rear']
                     else float('inf'))
        left, right = group(itf.LEFT), group(itf.RIGHT)
        target = bl.fresh_target(obs.target, obs.target_stamp, now,
                                 p['target_stale_timeout'])
        pose = (obs.odom[0] - self.shift[0], obs.odom[1] - self.shift[1],
                obs.odom[2])
        cmd = self.bm.step(now, target, front, rear, left, right, pose=pose)
        self.safety.note_update(now)
        sonars_ok = sfl.sonars_healthy(
            itf.SONAR_NAMES, obs.sonar_stamp, now, stale)
        required_ok = sfl.required_sonars_ok(
            p['safety_required_sonars'], obs.sonar_stamp, now, stale)
        lin, ang = self.safety.apply(
            now, cmd.linear, cmd.angular, sfl.front_minimum(front),
            sonars_ok, required_ok)
        return itf.Action(lin, ang, cmd.arm_action,
                          info={'state': self.bm.state,
                                'reason': self.bm.reason})

    def arm_result(self, success, now, action):
        """Pass the arm result to the state machine."""
        self.bm.arm_result(success, now, action)
