"""R16: dev's behavior plus a memory of items and a pickup order (SIM ONLY).

Everything dev does (approach, blind stretch, pick, avoidance, safety stage)
is unchanged. This class only decides WHICH target the behavior machine is
given: while a remembered item is chosen, the real detection is replaced by
one built from the memory (or the real one when it is within 0.4 m of it),
and while the chosen item is outside the camera image the behavior gets no
target and its search path drives to the item instead (``order.OrderSearch``).
"""
import dataclasses
import math
from collections import deque

import numpy as np

from dev_snapshot import behavior_logic as bl
from dev_snapshot import detection_logic as dl
from nav_bench import order as od
from nav_bench.baseline_dev import DevBaseline
from nav_bench.sim import floor_to_image, visible_mask

HISTORY_S = 3.0
LATENCY_S = 0.2           # the sim's detector latency (the method assumes it)
GOTO_TIMEOUT_S = 45.0     # give up on an item that cannot be reached
BLOCK_S = 60.0            # ... and do not try it again for this long
SEEN_RANGE = 1.5          # m, inside this a missing detection counts as a miss
STUCK_S = 10.0            # s without moving STUCK_M while searching: release
STUCK_M = 0.5             # ... the row policy, so a detection can free the robot


def parse(name):
    """'order:tour,ms=2' -> (policy, keyword arguments)."""
    body = name.split(':', 1)[1] if ':' in name else 'nearest'
    parts = [p for p in body.split(',') if p]
    policy = parts[0] if parts and '=' not in parts[0] else 'nearest'
    if policy not in od.POLICIES:
        raise ValueError('unknown policy %r in %r' % (policy, name))
    kw = {}
    for part in parts:
        if '=' not in part:
            continue
        key, _, val = part.partition('=')
        if key not in ('ms', 'merge', 'miss'):
            raise ValueError('unknown option %r in %r' % (key, name))
        kw[key] = float(val)
    return policy, {'min_sightings': int(kw.get('ms', 3)),
                    'merge': kw.get('merge', 0.3),
                    'miss_limit': int(kw.get('miss', 4))}


class OrderMethod(DevBaseline):
    """``DevBaseline`` with an item memory and a pickup-order policy."""

    def __init__(self, policy, name=None, **memory_options):
        """``memory_options``: ``ItemMemory`` arguments."""
        super().__init__(name=name or 'order:%s' % policy)
        self.policy = policy
        self.memory_options = memory_options

    def reset(self, info, rng):
        """Build the machine, then swap its search object."""
        super().reset(info, rng)
        self.search = od.OrderSearch(self.bm.p)
        self.bm._search = self.search
        self.mem = od.ItemMemory(**self.memory_options)
        self.cam = info.camera
        self.duration = info.duration_s
        self.hist = deque()
        self.goal = None
        self.goal_since = 0.0
        self.blocked = {}
        self.last_stamp = None
        self.collecting = False
        self.seen_arrivals = 0
        self.pick_world = None
        self.prev_state = bl.SEARCH
        self.skipped_goals = 0
        self.release_until = -math.inf
        self.anchor = None
        self.stuck_releases = 0

    # -- geometry ------------------------------------------------------------

    def _in_view(self, pose, wx, wy, max_range=math.inf):
        """True if the floor point is inside the camera image now."""
        bx, by = bl.to_base(pose, wx, wy)
        if math.hypot(bx, by) > max_range:
            return False
        uv = floor_to_image(np.array([[bx, by]]), self.cam)
        return bool(visible_mask(uv, 0.03)[0])

    # -- memory ----------------------------------------------------------------

    def _update_memory(self, obs, pose):
        """Fold the newest detector frame into the item memory."""
        if self.bm.state in (bl.PICK, bl.DEPOSIT, bl.STOW) or obs.arm_busy:
            return
        t = obs.target
        ok = (bl.valid_target(t, self.bm.p['min_confidence'])
              and bl._finite(t.get('base_x')) is not None
              and bl._finite(t.get('base_y')) is not None)
        if ok:
            seen_at = bl.pose_at(self.hist, obs.target_stamp - LATENCY_S,
                                 max_error=0.3) or pose
            wx, wy = bl.to_world(seen_at, t['base_x'], t['base_y'])
            self.mem.see(wx, wy, obs.t)
        elif t is None:
            # An empty frame: every item that is close and in view was missed.
            for it in list(self.mem.items):
                if self._in_view(pose, it.x, it.y, SEEN_RANGE):
                    if self.mem.miss(it) and it is self.goal:
                        self.goal = None

    def _watch_stuck(self, obs, pose):
        """Row policy only: a search that does not move lets detections in.

        Dev's search alone can wedge against an obstacle (RESULTS.md R16);
        without this, suppressing detections until a waypoint is reached
        would hold the robot there for the rest of the episode.
        """
        if self.bm.state != bl.SEARCH or self.goal is not None:
            self.anchor = None
            return
        if self.anchor is None or math.hypot(
                pose[0] - self.anchor[1], pose[1] - self.anchor[2]) > STUCK_M:
            self.anchor = (obs.t, pose[0], pose[1])
        elif obs.t - self.anchor[0] > STUCK_S:
            self.release_until = obs.t + STUCK_S
            self.stuck_releases += 1
            self.anchor = None

    # -- choosing ----------------------------------------------------------------

    def _choose(self, obs, pose):
        """Pick (or keep) the goal item; only while the behavior is searching."""
        if self.bm.state != bl.SEARCH:
            return
        now = obs.t
        if self.policy == 'row':
            if self.search.arrivals != self.seen_arrivals:
                self.seen_arrivals = self.search.arrivals
                self.collecting = True
        if self.goal is not None and (
                self.goal not in self.mem.items
                or now - self.goal_since > GOTO_TIMEOUT_S):
            if self.goal in self.mem.items:
                self.blocked[self.goal.uid] = now + BLOCK_S
                self.skipped_goals += 1
            self.goal = None
        if self.goal is None:
            cands = [it for it in self.mem.confirmed()
                     if self.blocked.get(it.uid, 0.0) <= now]
            if self.policy == 'row' and not (self.collecting and cands):
                self.collecting = False
                cands = []
            self.goal = od.choose(self.policy, pose, cands,
                                  self.duration - now)
            self.goal_since = now

    # -- feeding the behavior ------------------------------------------------------

    def _synthetic(self, pose, now, frame):
        """A target built from the goal item as the detector would report it."""
        g = self.goal
        bx, by = bl.to_base(pose, g.x, g.y)
        uv = floor_to_image(np.array([[bx, by]]), self.cam)[0]
        w, h, size = 640.0, 480.0, 40.0
        return dl.build_target(
            uv[0] * w - size / 2, uv[1] * h - size, uv[0] * w + size / 2,
            uv[1] * h, w, h, 0.6, frame, 0.1, camera=self.cam)

    def _rewrite(self, obs, pose):
        """The observation the behavior machine is given."""
        state = self.bm.state
        if self.goal is None:
            if self.policy == 'row' and state == bl.SEARCH \
                    and not self.collecting and obs.t >= self.release_until:
                return dataclasses.replace(obs, target=None)
            return obs
        if state not in (bl.SEARCH, bl.APPROACH):
            return obs
        g = self.goal
        if not self._in_view(pose, g.x, g.y):
            return dataclasses.replace(obs, target=None)
        t = obs.target
        if bl.valid_target(t, self.bm.p['min_confidence']) \
                and bl._finite(t.get('base_x')) is not None \
                and bl._finite(t.get('base_y')) is not None:
            wx, wy = bl.to_world(pose, t['base_x'], t['base_y'])
            if math.hypot(wx - g.x, wy - g.y) <= 0.4:
                return obs                      # the real detection will do
        frame = (t or {}).get('frame_number', 0)
        return dataclasses.replace(
            obs, target=self._synthetic(pose, obs.t, frame),
            target_stamp=obs.t)

    # -- Method API ------------------------------------------------------------------

    def step(self, obs):
        """Update the memory, choose, feed the behavior, act like dev."""
        x, y, yaw = obs.odom
        pose = (x - self.shift[0], y - self.shift[1], yaw)
        self.hist.append((obs.t, pose))
        while self.hist and obs.t - self.hist[0][0] > HISTORY_S:
            self.hist.popleft()
        if obs.target_stamp is not None and obs.target_stamp != self.last_stamp:
            self.last_stamp = obs.target_stamp
            self._update_memory(obs, pose)
        if self.policy == 'row':
            self._watch_stuck(obs, pose)
        self._choose(obs, pose)
        self.search.goal = (self.goal.x, self.goal.y) if self.goal else None
        act = super().step(self._rewrite(obs, pose))
        if self.bm.state == bl.PICK and self.prev_state != bl.PICK:
            self.pick_world = bl.to_world(
                pose, *(self.bm._pick_xy or (0.48, 0.0)))
        self.prev_state = self.bm.state
        return act

    def arm_result(self, success, now, action):
        """A finished pick (good or not) removes the item it was aimed at."""
        super().arm_result(success, now, action)
        if action == 'pick' and self.pick_world is not None:
            gone = self.mem.remove_nearest(*self.pick_world, 0.6)
            if gone is self.goal:
                self.goal = None
            self.pick_world = None
