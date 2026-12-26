"""Pure-Python sonar scheduling and validity rules (no ROS, no GPIO).

HC-SR04 modules hear each other's pings, so the array is fired round-robin,
one sensor at a time, with a settle gap between pings. A reading is always a
real number: no echo or beyond max range means "no obstacle" and is reported
at max range (never 0). Sensors that stop updating are treated as blocked by
the behavior node via ``apply_staleness``.
"""

import math

from trash_vision import ultrasonic_logic as ul

OK = 'ok'
NO_ECHO = 'no_echo'        # nothing heard: no obstacle within range
TOO_CLOSE = 'too_close'    # inside the blind zone: obstacle, report min range
OUT_OF_RANGE = 'out_of_range'  # echo from beyond max range: no obstacle


class SonarScheduler:
    """Round-robin firing order with a minimum gap between pings."""

    def __init__(self, names, settle_gap_s=0.06):
        """Fire ``names`` in order, at least ``settle_gap_s`` apart."""
        self.names = list(names)
        self.settle_gap_s = max(0.0, float(settle_gap_s))
        self._index = 0
        self._last_fire = None

    def next_due(self, now):
        """Name of the sensor to fire now, or None if the gap has not passed.

        Call ``fired(now)`` after the ping (and its echo wait) has finished;
        the settle gap counts from that moment.
        """
        if not self.names:
            return None
        if (self._last_fire is not None
                and now - self._last_fire < self.settle_gap_s):
            return None
        return self.names[self._index]

    def fired(self, now):
        """Record that the current sensor was fired and move to the next."""
        self._last_fire = now
        self._index = (self._index + 1) % max(1, len(self.names))

    def cycle_time_s(self, echo_timeout_s):
        """Worst-case time for one full round of the array."""
        return len(self.names) * (self.settle_gap_s + echo_timeout_s)


def try_ping(ping):
    """Run ``ping()``; return (True, pulse_s or None) or (False, None).

    A GPIO error must not look like "no obstacle": the caller publishes
    nothing when this returns False, so the sensor goes stale (blocked).
    """
    try:
        return True, ping()
    except Exception:
        return False, None


def measure_echo(read_pin, clock, timeout_s):
    """Time the echo pulse; return its width in seconds or None.

    ``read_pin()`` returns the echo level (truthy = high); ``clock()`` returns
    seconds. Gives up (None) if the line never goes high or never falls
    within ``timeout_s`` of the call. Trigger the sensor before calling.
    """
    deadline = clock() + timeout_s
    while not read_pin():
        if clock() > deadline:
            return None
    start = clock()
    while read_pin():
        if clock() > deadline:
            return None
    return clock() - start


def validate_range(pulse_s, min_range=ul.HC_SR04_MIN_RANGE_M,
                   max_range=ul.HC_SR04_MAX_RANGE_M):
    """Turn an echo pulse width into (range_m, status). Never returns 0/inf.

    No echo and out of range both give ``max_range`` (no obstacle). A reading
    inside the blind zone gives ``min_range`` (obstacle very close).
    """
    distance = ul.echo_to_distance(pulse_s)
    if distance is None or math.isnan(distance):
        return max_range, NO_ECHO
    if distance < min_range:
        return min_range, TOO_CLOSE
    if distance > max_range:
        return max_range, OUT_OF_RANGE
    return float(distance), OK


def sonar_age(now, last_update):
    """Seconds since a sensor last updated; inf if it never has."""
    if last_update is None:
        return math.inf
    return max(0.0, now - last_update)


def apply_staleness(names, ranges, stamps, now, stale_after_s,
                    blocked_value=0.0, missing_value=math.inf):
    """List of ranges (in ``names`` order) with stale sensors set to blocked.

    A sensor that has reported before but not within ``stale_after_s`` reads
    ``blocked_value`` (0.0 = obstacle touching). A sensor that has never
    reported is treated as not installed and reads "nothing seen" (inf), so
    a partly assembled robot still runs; ``sonar_test`` finds dead sensors.
    ``missing_value`` overrides that (0.0 = a never-heard sensor is blocked).
    """
    out = []
    for name in names:
        stamp = stamps.get(name)
        if stamp is None or name not in ranges:
            out.append(missing_value)
        elif sonar_age(now, stamp) > stale_after_s:
            out.append(blocked_value)
        else:
            out.append(ranges[name])
    return out


# Firing order and sensor health (review findings #2 and #3, item 49).
# Defaults set by the agent; Bryan may override them in robot.yaml.

ROUND_ROBIN = 'round_robin'
FRONT_PRIORITY = 'front_priority'
FIRING_ORDERS = (ROUND_ROBIN, FRONT_PRIORITY)

# Ping outcomes that point at wiring, not at the scene.
NO_RISE = 'no_rise'        # echo never went high: broken echo/trig wire
STUCK_HIGH = 'stuck_high'  # echo already high before the trigger
PING_ERROR = 'ping_error'  # GPIO raised an exception
NO_FALL = 'no_fall'        # echo rose but did not fall in time: nothing seen
FAULTS = (NO_RISE, STUCK_HIGH, PING_ERROR)


def firing_order(names, mode=FRONT_PRIORITY, priority=None):
    """Sequence the scheduler cycles through (a name may repeat).

    ``round_robin`` fires each sensor once per round. ``front_priority``
    fires every priority sensor (default: the front pair) after each other
    sensor, so the sensors that guard forward motion update about three
    times as often. Unknown modes raise ValueError.
    """
    names = list(names)
    if mode == ROUND_ROBIN:
        return names
    if mode != FRONT_PRIORITY:
        raise ValueError('firing_order must be one of %s, not %r'
                         % (', '.join(FIRING_ORDERS), mode))
    if priority is None:
        priority = ul.FRONT_NAMES
    first = [n for n in names if n in priority]
    rest = [n for n in names if n not in priority]
    if not first or not rest:
        return names
    order = []
    for name in rest:
        order += first + [name]
    return order


def worst_revisit_s(order, slot_s):
    """{name: worst seconds between two firings of that sensor}.

    ``slot_s`` is the worst time of one ping slot (settle gap + echo
    timeout). Used to check the order against ``sonar_stale_timeout``.
    """
    n = len(order)
    out = {}
    for name in set(order):
        idx = [i for i, x in enumerate(order) if x == name]
        gaps = [(idx[(k + 1) % len(idx)] - i) % n or n
                for k, i in enumerate(idx)]
        out[name] = max(gaps) * slot_s
    return out


def ping_with_status(trigger, read_pin, clock, timeout_s):
    """Fire one sensor; return (pulse_s or None, status).

    Checks the echo line is low before triggering (``STUCK_HIGH``), then
    times the pulse. ``NO_RISE`` (line never went high) means a broken wire
    or dead module: a working HC-SR04 always raises echo after its burst,
    even with nothing in range. ``NO_FALL`` (rose, never fell in time) is
    the normal "nothing in range" case and is not a fault.
    """
    if read_pin():
        return None, STUCK_HIGH
    trigger()
    deadline = clock() + timeout_s
    while not read_pin():
        if clock() > deadline:
            return None, NO_RISE
    start = clock()
    while read_pin():
        if clock() > deadline:
            return None, NO_FALL
    return clock() - start, OK


class SonarHealth:
    """Per-sensor count of consecutive wiring faults.

    ``update`` returns ``'ok'`` (publish the reading), ``'pending'`` (a
    fault below the limit: publish nothing) or ``'faulty'`` (limit reached:
    publish the sensor as blocked). One good ping clears the count.
    ``fault_limit`` <= 0 turns the check off (every ping counts as ok,
    the old behavior: a dead echo wire reads as max range).
    """

    def __init__(self, fault_limit=3):
        """Flag a sensor after ``fault_limit`` faults in a row."""
        self.fault_limit = int(fault_limit)
        self.counts = {}

    def update(self, name, status):
        """Record one ping outcome for ``name``; return its health."""
        if self.fault_limit <= 0 or status not in FAULTS:
            self.counts[name] = 0
            return 'ok'
        self.counts[name] = self.counts.get(name, 0) + 1
        if self.counts[name] >= self.fault_limit:
            return 'faulty'
        return 'pending'
