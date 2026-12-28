"""R19: dev's behavior with a different final approach (SIM ONLY).

Dev's state machine, search, avoidance, blind stretch rules (trigger, stop
rule, give-up limits), pick, recover and safety stage are unchanged. What
changes, per method name ``appr:<law>[,key=value...]``:

* ``law``: the steering law that drives APPROACH and BLIND (``approach.py``:
  ``dev`` = dev's own, ``turn``, ``polar``, ``pursuit``; ``pid`` replaces only
  the APPROACH steering). The twist is scaled by dev's front-sonar rule; when
  that rule says stop, dev's own avoid turn is kept.
* ``lat=1``: the item position is converted with the robot pose at the time
  of the picture (now minus the detector delay ``LATENCY``), which is what
  dev's real node does with ``seen_pose``. ``lat=0``: pose at arrival of the
  message, which is what ``dev_baseline`` in nav_bench has always done.
* ``relook=N``: on entering BLIND stop, wait for N new detections taken at
  standstill, take their median, drive from that estimate. ``gate`` m > 0
  (the first version had none) keeps only detections within ``gate`` of the
  estimate held at the stop: the detector reports ONE of the items in view
  per picture, so consecutive pictures can show different items.
* ``tolx`` (dev ``blind_tolerance``, the forward error that counts as
  arrived; dev 0.03, so dev stops with the item up to 3 cm too far ahead)
  and ``ltol`` (``blind_lateral_tolerance``, dev 0.05);
* ``trig`` (dev ``blind_trigger_floor_y``), ``bspeed`` (``blind_speed``),
  ``full=1`` (blind from the first sighting: trigger 0, limits raised).

Where the estimate is handed to dev's machine (``_target_world``, the stored
position its blind stretch and its arrival test read) the harness writes it
directly; this is the one place a private attribute of the snapshot is set.
"""
import math
from collections import deque

import numpy as np

from dev_snapshot import behavior_logic as bl
from nav_bench import approach as ap
from nav_bench import interface as itf
from nav_bench.baseline_dev import DevBaseline
from dev_snapshot import safety_logic as sfl
from dev_snapshot import sonar_scheduler as ss

LATENCY = 0.2          # s, the sim's detector delay (SimParams), measured
#                        on the Pi 5 as 0.257 s; a real value must be given
SETTLE = 0.5           # s after stopping before a relook sample counts
RELOOK_MAX = 2.0       # s to wait for samples before using what exists
OVERRIDE = (bl.APPROACH, bl.BLIND)


def parse(name):
    """'appr:polar,ka=3,lat=1,relook=3' -> (law, options)."""
    body = name.split(':', 1)[1] if ':' in name else 'dev'
    parts = [x for x in body.split(',') if x]
    law = parts[0] if parts and '=' not in parts[0] else 'dev'
    if law not in ap.LAWS:
        raise ValueError('unknown law %r in %r' % (law, name))
    opts = {}
    for part in parts:
        if '=' in part:
            k, _, v = part.partition('=')
            opts[k] = float(v)
    return law, opts


class ApproachMethod(DevBaseline):
    """``DevBaseline`` with a swappable final approach."""

    def __init__(self, law='dev', name=None, lat=1, relook=0, trig=None,
                 bspeed=None, full=0, tolx=None, ltol=None,
                 gate=0.0, **law_options):
        params = {}
        if tolx is not None:
            params['blind_tolerance'] = float(tolx)
        if ltol is not None:
            params['blind_lateral_tolerance'] = float(ltol)
        if trig is not None:
            params['blind_trigger_floor_y'] = float(trig)
        if bspeed is not None:
            params['blind_speed'] = float(bspeed)
        if full:
            params.update(blind_trigger_floor_y=0.0, blind_lost_floor_y=0.0,
                          blind_max_distance=4.0, blind_timeout=60.0,
                          approach_timeout=60.0)
        super().__init__(params=params, name=name or 'appr:%s' % law)
        self.law_name = law
        self.law_options = law_options
        self.lat = int(lat)
        self.relook = int(relook)
        self.gate = float(gate)

    def reset(self, info, rng):
        """Fresh machine, estimate and law."""
        super().reset(info, rng)
        self.law = ap.make_law(self.law_name, **self.law_options)
        self.hist = deque(maxlen=60)
        self.item = None             # (x, y) believed item, shifted odom
        self._msg = None             # last detector message used
        self._aug = None             # (message, copy with seen_pose)
        self._rl_start = None
        self._rl_done = False
        self._rl_ref = None
        self._samples = []
        self.stats = {'relooks': 0, 'relook_samples': 0,
                      'relook_rejected': 0}

    # -- estimate ---------------------------------------------------------

    def _pose_for(self, stamp, pose):
        """Pose at the time of the picture, or the present pose."""
        if self.lat and stamp is not None:
            got = bl.pose_at(self.hist, stamp - LATENCY)
            if got is not None:
                return got
        return pose

    def _new_sample(self, obs, pose):
        """World position from a not yet used, valid detector message."""
        t = obs.target
        if t is None or t is self._msg or obs.target_stamp is None:
            return None
        self._msg = t
        if not bl.valid_target(t, self.params['min_confidence']):
            return None
        bx, by = bl._finite(t.get('base_x')), bl._finite(t.get('base_y'))
        if bx is None or by is None:
            return None
        return bl.to_world(self._pose_for(obs.target_stamp, pose), bx, by)

    def _augmented(self, target, stamp, pose):
        """Detector message with ``seen_pose`` (dev reads it), cached so
        dev sees one object per message."""
        if target is None or not self.lat:
            return target
        if self._aug is not None and self._aug[0] is target:
            return self._aug[1]
        copy = dict(target, seen_pose=self._pose_for(stamp, pose))
        self._aug = (target, copy)
        return copy

    # -- one tick ---------------------------------------------------------

    def step(self, obs):
        """Dev's tick with the approach twist replaced."""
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
        pose = (obs.odom[0] - self.shift[0], obs.odom[1] - self.shift[1],
                obs.odom[2])
        self.hist.append((now, pose))
        target = bl.fresh_target(obs.target, obs.target_stamp, now,
                                 p['target_stale_timeout'])
        sample = self._new_sample(obs, pose)
        state = self.bm.state
        if state not in OVERRIDE:
            # between approaches the old estimate must not leak into the next
            self.item = None
            self._samples = []
            self._rl_start, self._rl_done = None, False
            if self.law is not None:
                self.law.reset()
        if state == bl.BLIND and self.item is not None:
            self.bm._target_world = self.item
        tgt = self._augmented(target, obs.target_stamp, pose)
        cmd = self.bm.step(now, tgt, front, rear, left, right, pose=pose)
        lin, ang = cmd.linear, cmd.angular
        new = self.bm.state
        if sample is not None and new in OVERRIDE and state in (
                bl.SEARCH, bl.APPROACH):
            self.item = sample          # a message dev's machine read too
        if self.item is None and new in OVERRIDE:
            self.item = self.bm._target_world     # dev's own, same message
        if new == bl.BLIND and self.item is not None:
            self.bm._target_world = self.item
        if cmd.arm_action is None and new in OVERRIDE:
            lin, ang = self._override(obs, pose, target, sample, cmd, front)
        if new != bl.BLIND:
            self._rl_start, self._rl_done = None, False
        self.safety.note_update(now)
        sonars_ok = sfl.sonars_healthy(
            itf.SONAR_NAMES, obs.sonar_stamp, now, stale)
        required_ok = sfl.required_sonars_ok(
            p['safety_required_sonars'], obs.sonar_stamp, now, stale)
        lin, ang = self.safety.apply(
            now, lin, ang, sfl.front_minimum(front), sonars_ok, required_ok)
        return itf.Action(lin, ang, cmd.arm_action,
                          info={'state': self.bm.state,
                                'reason': self.bm.reason})

    def _override(self, obs, pose, target, sample, cmd, front):
        """The twist for APPROACH or BLIND from the chosen law."""
        p = self.params
        now = obs.t
        state = self.bm.state
        if state == bl.BLIND and self.relook and not self._rl_done:
            held = self._relook(now, sample)
            if held:
                return 0.0, 0.0
        if self.item is None:
            return cmd.linear, cmd.angular
        scale, _ = self.bm._obstacle_scale(front)
        if scale == 0.0:
            return cmd.linear, cmd.angular        # dev's avoid turn
        v_max = p['blind_speed'] if state == bl.BLIND else p['approach_speed']
        gp = {'pick_x': p['blind_pick_x'], 'tol_x': p['blind_tolerance'],
              'gain': p['turn_gain'], 'max_turn': p['max_turn_speed']}
        if self.law_name == 'dev':
            return cmd.linear, cmd.angular
        if self.law_name == 'pid':
            if state == bl.BLIND or target is None:
                return cmd.linear, cmd.angular
            self.law.update(float(target['horizontal_error']),
                            obs.target_stamp)
            v, w = self.law.step(v_max, gp)
            return v * scale, w
        v, w = self.law.step(pose, self.item, v_max, gp)
        return v * scale, w

    def _relook(self, now, sample):
        """True while standing still collecting samples (BLIND only)."""
        if self._rl_start is None:
            self._rl_start = now
            self._samples = []
            self._rl_ref = self.item
            self.stats['relooks'] += 1
        if sample is not None and now - self._rl_start >= SETTLE:
            ref = self._rl_ref
            if self.gate > 0 and ref is not None and math.hypot(
                    sample[0] - ref[0], sample[1] - ref[1]) > self.gate:
                self.stats['relook_rejected'] += 1      # another item
            else:
                self._samples.append(sample)
        waited = now - self._rl_start
        if len(self._samples) >= self.relook or waited >= RELOOK_MAX:
            if self._samples:
                xs = [s[0] for s in self._samples]
                ys = [s[1] for s in self._samples]
                self.item = (float(np.median(xs)), float(np.median(ys)))
                self.bm._target_world = self.item
                self.stats['relook_samples'] += len(self._samples)
            self._rl_done = True
            return False
        return True
