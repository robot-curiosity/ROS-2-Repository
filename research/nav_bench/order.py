"""R16: in what order to pick up litter (SIM ONLY, pure logic).

Dev's behavior has no memory of items: it chases whatever the detector shows
now and forgets the rest. Here the method remembers every item the detector
has reported, in the odometry frame, and a policy chooses which remembered
item to go for next:

* ``nearest``  - the closest remembered item (straight line);
* ``tour``     - the first item of a 2-opt tour over all remembered items,
                 starting at the robot (open path, no return);
* ``orient``   - like ``tour``, but items are dropped from the tour while it
                 does not fit in the time left (orienteering with a limit);
* ``row``      - finish the current search row (dev's lawnmower), and only
                 when a waypoint is reached go and collect the remembered
                 items, nearest first, until none is left.

All constants are the method's own assumptions, not measurements.
"""
import math

from dev_snapshot import search_pattern as sp

# What a pick costs in the sim (pick 8 s, deposit 4 s, stow 3 s); the method
# assumes it knows this. TODO: Bryan, real arm timings.
SERVICE_S = 15.0
SPEED = 0.2          # m/s, dev's approach and search speed
VIEW_DIST = 1.3      # m, where the robot stands to look at a close item
NEAR = 1.4           # m, closer than this the robot first backs off to look


def wrap(angle):
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class Item:
    """One remembered item: position in the odometry frame."""

    def __init__(self, uid, x, y, t):
        """First sighting at time ``t``."""
        self.uid, self.x, self.y = uid, x, y
        self.n, self.last, self.misses = 1, t, 0


class ItemMemory:
    """Detections merged into items; an item counts once seen enough times."""

    def __init__(self, merge=0.3, min_sightings=3, miss_limit=4, alpha=0.5):
        """``merge`` m: same item if closer. ``alpha``: weight of the newest
        sighting (odometry drifts, so newer is closer to the robot's frame).
        """
        self.merge, self.min_sightings = merge, min_sightings
        self.miss_limit, self.alpha = miss_limit, alpha
        self.items = []
        self._next_id = 0
        self.version = 0

    def see(self, x, y, t):
        """Add a sighting; returns the item it was merged into."""
        best, best_d = None, self.merge
        for it in self.items:
            d = math.hypot(it.x - x, it.y - y)
            if d <= best_d:
                best, best_d = it, d
        if best is None:
            best = Item(self._next_id, x, y, t)
            self._next_id += 1
            self.items.append(best)
        else:
            best.n += 1
            a = max(1.0 / best.n, self.alpha)
            best.x += a * (x - best.x)
            best.y += a * (y - best.y)
            best.last, best.misses = t, 0
        self.version += 1
        return best

    def confirmed(self):
        """Items seen at least ``min_sightings`` times."""
        return [it for it in self.items if it.n >= self.min_sightings]

    def miss(self, item):
        """The item should have been seen and was not; True if it was dropped."""
        item.misses += 1
        if item.misses >= self.miss_limit:
            self.remove(item)
            return True
        return False

    def remove(self, item):
        """Forget an item."""
        if item in self.items:
            self.items.remove(item)
            self.version += 1

    def remove_nearest(self, x, y, radius):
        """Forget the item closest to (x, y) within ``radius``; return it."""
        best, best_d = None, radius
        for it in self.items:
            d = math.hypot(it.x - x, it.y - y)
            if d <= best_d:
                best, best_d = it, d
        if best is not None:
            self.remove(best)
        return best


# -- tours -----------------------------------------------------------------

def path_length(start, pts, order):
    """Length of the open path start -> pts[order[0]] -> pts[order[1]] ..."""
    total, here = 0.0, start
    for k in order:
        total += math.hypot(pts[k][0] - here[0], pts[k][1] - here[1])
        here = pts[k]
    return total


def nearest_order(start, pts):
    """Greedy nearest-neighbour order of all points."""
    left, order, here = list(range(len(pts))), [], start
    while left:
        k = min(left, key=lambda i: math.hypot(pts[i][0] - here[0],
                                               pts[i][1] - here[1]))
        left.remove(k)
        order.append(k)
        here = pts[k]
    return order


def two_opt(start, pts, order=None):
    """Improve an open path by reversing segments until nothing gets shorter."""
    order = list(order if order is not None else nearest_order(start, pts))
    best = path_length(start, pts, order)
    improved = True
    while improved:
        improved = False
        for i in range(len(order) - 1):
            for j in range(i + 1, len(order)):
                cand = order[:i] + order[i:j + 1][::-1] + order[j + 1:]
                length = path_length(start, pts, cand)
                if length < best - 1e-9:
                    order, best, improved = cand, length, True
    return order


def tour_time(start, pts, order, speed=SPEED, service=SERVICE_S):
    """Seconds to drive the path and pick every item on it."""
    return path_length(start, pts, order) / speed + service * len(order)


def orienteer(start, pts, time_left, speed=SPEED, service=SERVICE_S):
    """A tour that fits in ``time_left``: drop the costliest item until it does.

    With one point per item and every item worth 1, the best subset is the
    largest one that fits; dropping the item whose removal saves the most
    time is a greedy way to find it (not exact).
    """
    order = two_opt(start, pts)
    while order and tour_time(start, pts, order, speed, service) > time_left:
        base = path_length(start, pts, order)
        drop = max(range(len(order)), key=lambda k: base - path_length(
            start, pts, order[:k] + order[k + 1:]))
        order = order[:drop] + order[drop + 1:]
    return order


POLICIES = ('nearest', 'tour', 'orient', 'row')


def choose(policy, pose, items, time_left):
    """The item to go for next under ``policy``, or None."""
    if not items:
        return None
    start = (pose[0], pose[1])
    pts = [(it.x, it.y) for it in items]
    if policy in ('nearest', 'row'):
        return items[nearest_order(start, pts)[0]]
    if policy == 'tour':
        return items[two_opt(start, pts)[0]]
    if policy == 'orient':
        order = orienteer(start, pts, time_left)
        return items[order[0]] if order else None
    raise ValueError('unknown policy %r' % policy)


# -- driving to a remembered item --------------------------------------------

def goto_command(pose, goal, speed):
    """(linear, angular) toward a remembered item that is not in the image.

    Far away: drive at it. Closer than ``NEAR``: first go to a viewing point
    ``VIEW_DIST`` from the item on the robot's side of it (the camera cannot
    see the first 0.69 m), then turn to face the item.
    """
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    dist = math.hypot(dx, dy)
    aim = goal
    if dist <= NEAR:
        if dist < 1e-6:
            ux, uy = -math.cos(pose[2]), -math.sin(pose[2])
        else:
            ux, uy = -dx / dist, -dy / dist
        aim = (goal[0] + VIEW_DIST * ux, goal[1] + VIEW_DIST * uy)
    ax, ay = aim[0] - pose[0], aim[1] - pose[1]
    if math.hypot(ax, ay) < 0.15:
        err = wrap(math.atan2(dy, dx) - pose[2])
        ang = max(-0.8, min(0.8, 2.0 * err))
        if abs(ang) < 0.3:
            ang = math.copysign(0.3, ang if ang else 1.0)
        return 0.0, ang
    err = wrap(math.atan2(ay, ax) - pose[2])
    ang = max(-0.8, min(0.8, 1.5 * err))
    if abs(err) > 0.5:
        return 0.0, ang
    return speed * max(0.0, math.cos(err)), ang


class OrderSearch(sp.LawnmowerSearch):
    """Dev's lawnmower, except while ``goal`` is set: then drive to the goal.

    ``arrivals`` counts the waypoints the lawnmower has reached or skipped
    (the ``row`` policy collects when it changes).
    """

    def __init__(self, params=None):
        """Same arguments as ``LawnmowerSearch``."""
        super().__init__(params)
        self.goal = None
        self.arrivals = 0

    def _next(self):
        self.arrivals += 1
        super()._next()

    def step(self, pose, now):
        """Lawnmower step, or a step toward the goal."""
        if self.goal is None:
            return super().step(pose, now)
        return goto_command(pose, self.goal, float(self.p['search_speed']))
