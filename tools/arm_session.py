#!/usr/bin/env python3
"""Supervised arm session: an operator lends the SO-101 arm to a remote helper.

The OPERATOR (next to the arm, hand near the 12 V switch) starts this on the Pi. It uses
Christopher's so101_pickup package for planning, limits and the servo lock, and offers a few
bounded commands on 127.0.0.1 for a limited time. The helper never holds the lock keys.

  python3 arm_session.py --so101 PATH/so101_pickup            simulated arm, nothing is opened
  python3 arm_session.py --so101 PATH/so101_pickup --live     the real arm

Live needs ALL of: the two servo lock keys, all four [physical] gates, a joint calibration
file, and the phrase typed at the keyboard. This program checks them, never sets them. If the
calibration is not validated, every move is slow and positions may be centimetres off: put the
object under the jaws when they are already low, and correct from photos.

Operator keys, any time, each followed by Enter:
  (just Enter)  STOP and hold. The helper is refused until you type ok.
  ok            allow the next 10 minutes, or resume after a stop
  quit          stop, hold, end the session. Torque stays ON: support the arm before release.

The arm may stand on a book: heights are measured from its base, and it may reach below it. Low
moves are slow, and it stops by itself when a motor lags (stall) or draws more current than it
does in free air. Touching the table that way is how it learns where the table is.

The fastest stop is always the 12 V switch.
"""
import argparse
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import sys
import threading
import time
import tomllib

PHRASE = 'I AM NEXT TO THE ARM'
GRANT_S = 600.0            # each "ok" lasts this long
MAX_VEL_DEG_S = 25.0       # never faster, whatever the settings say
LOW_VEL_DEG_S = 12.0       # when either end of the move is low
LOW_Z_M = 0.05             # heights are above the arm BASE
TRAVEL_Z_M = 0.06          # sideways moves need both ends at least this high
SIDEWAYS_M = 0.015
DEEPEST_Z_M = -0.25        # lowest reach below the base; contact stops it long before
CONTACT_LAG_DEG = 3.0      # slow moves: extra lag over the lag at the start = touching something
FREE_CURRENT_FACTOR = 1.6  # current above this times the free-air peak = touching something
SETTLE_IN_S = 0.4          # after a touch the first moment of the next move still shows pressure
CURRENT_FLOOR = 60         # raw units (about 6.5 mA each); never stop below this
MAX_TEMP_C = 55
MAX_SQUEEZE_DEG = 6.0
READY = (0.20, 0.0, 0.15)
BEHIND_DEG = (0.0, -60.0, -75.0, -60.0)   # over its own head: jaws about 27 cm behind the base, pointing back


class Refused(Exception):
    """The command was not started; nothing moved."""


class Fault(Exception):
    """A health limit was hit while moving."""


class Contact(Exception):
    """A motor stalled or drew unexpected current."""


class GuardedIO:
    """ServoIO/SimIO plus a health check of one servo on every position read."""

    def __init__(self, io, bus):
        self.io, self.bus = io, bus
        self.names = list(io.ids)
        self.k = 0
        self.health = {}
        self.learning = False                             # True during free-air moves
        self.free_peak = {}
        self.over = {}
        self.hot = {}
        self.judge_from = math.inf                        # current is judged only once a move is under way

    def __getattr__(self, name):
        return getattr(self.io, name)

    def check_one(self, name):
        if self.bus is None:
            return
        b = self.bus.read(self.io.ids[name], 60, 11)     # load, voltage, temperature, status, current
        raw = b[0] | (b[1] << 8)
        load = (raw & 0x3FF) * (-1 if raw & 0x400 else 1)
        amps = (b[9] | (b[10] << 8)) & 0x7FFF
        self.health[name] = {'load': load, 'volt': b[2] / 10.0, 'temp_c': b[3], 'status': b[5], 'current': amps}
        # One wild reading (30 C, 74 C, 30 C within a second) is not heat: three in a row, about 0.4 s, is.
        self.hot[name] = self.hot.get(name, 0) + 1 if b[3] >= MAX_TEMP_C else 0
        if self.hot[name] >= 3:
            raise Fault('%s is %d C (limit %d)' % (name, b[3], MAX_TEMP_C))
        if b[5] & ~0x20:                                  # overload (0x20) is normal for a gripping jaw
            raise Fault('%s reports status 0x%02x' % (name, b[5]))
        if b[5] and name != 'gripper':
            raise Fault('%s reports overload' % name)
        if self.learning:
            self.free_peak[name] = max(self.free_peak.get(name, 0), amps)
        elif name != 'gripper' and name in self.free_peak and time.monotonic() >= self.judge_from:
            limit = max(CURRENT_FLOOR, FREE_CURRENT_FACTOR * self.free_peak[name])
            self.over[name] = self.over.get(name, 0) + 1 if amps > limit else 0
            if self.over[name] >= 2:
                raise Contact('%s draws %d, more than %d' % (name, amps, limit))

    def check_all(self):
        for n in self.names:
            self.check_one(n)
            while self.hot.get(n):                        # settle a hot reading before anything moves
                time.sleep(0.05)
                self.check_one(n)

    def read_ticks(self):
        t = self.io.read_ticks()
        self.check_one(self.names[self.k % len(self.names)])
        self.k += 1
        return t


class Session:
    """All limits live here. Commands either finish, or stop and hold."""

    def __init__(self, pkg, io, cal, kin, cfg, bus=None, log_path=None, clock=time.monotonic):
        self.pkg, self.cal, self.kin = pkg, cal, kin
        self.cfg = json.loads(json.dumps(cfg))            # private copy
        m = self.cfg['motion']
        # Joint zeros that nobody measured can be several degrees off: go slowly everywhere.
        m['max_vel_deg_s'] = min(m['max_vel_deg_s'], MAX_VEL_DEG_S if cal.fully_validated else LOW_VEL_DEG_S)
        self.cfg['workspace']['z_min_m'] = DEEPEST_Z_M    # the arm stands on a book: contact finds the table
        self.io = GuardedIO(io, bus)
        self.clock = clock
        self.cancel = threading.Event()
        self.busy = threading.Lock()
        self.ok_until = 0.0
        self.end_at = 0.0
        self.ended = False
        self.stopped = 'waiting for the operator to type ok'
        self.last_cmd_q = None                            # last commanded pose, rad
        self.grip_cmd = None                              # last commanded jaw opening, 0..1
        self.log_path = log_path
        self.t0 = time.time()

    # -- operator ---------------------------------------------------------------------
    def grant(self):
        if self.ended:
            return
        self.cancel.clear()
        self.stopped = None
        self.ok_until = min(self.clock() + GRANT_S, self.end_at)

    def stop(self, why):
        self.stopped = why
        self.cancel.set()

    def why_not(self):
        if self.ended:
            return 'session ended'
        if self.clock() >= self.end_at:
            return 'session time is over'
        if self.stopped:
            return 'stopped: %s' % self.stopped
        if self.clock() >= self.ok_until:
            return 'waiting for the operator to type ok'
        return None

    # -- helpers ----------------------------------------------------------------------
    def log(self, **rec):
        rec = {'t': round(time.time(), 3), **rec}
        if self.log_path:
            with open(self.log_path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec, default=float) + '\n')

    def measured(self):
        import numpy as np
        ticks = self.io.read_ticks()
        return ticks, np.array(self.cal.ticks_to_q(ticks)), self.cal.gripper.to_fraction(ticks['gripper'])

    def start_pose(self):
        """Continue from the last command when the arm is still there, else from where it is."""
        import numpy as np
        _, q, g = self.measured()
        if self.last_cmd_q is not None and np.max(np.abs(q - self.last_cmd_q)) < math.radians(5.0):
            q = self.last_cmd_q
            g = self.grip_cmd if self.grip_cmd is not None else g
        return q.copy(), min(max(g, 0.0), 1.0)

    def _run(self, legs, slow):
        """Plan, check every waypoint, then stream. Raises Refused before anything moves."""
        import numpy as np
        p, cfg = self.pkg, json.loads(json.dumps(self.cfg))
        if slow:
            cfg['motion']['max_vel_deg_s'] = min(cfg['motion']['max_vel_deg_s'], LOW_VEL_DEG_S)
        plan = p.PickupPlan(np.zeros(3), np.zeros(3), legs, [])
        try:
            for leg in legs:
                p.interpolate_leg(leg, self.kin, cfg)
            p.preflight(plan, self.kin, self.cal, cfg)
        except p.PlanError as exc:
            raise Refused(str(exc)) from exc
        self.io.check_all()
        worst = 0.0
        self.io.over = {}
        self.io.judge_from = time.monotonic() + SETTLE_IN_S
        self.io.learning = not slow and legs[0].kind == 'joint'
        try:
            for leg in legs:
                if self.why_not():
                    raise Fault(self.why_not())
                worst = max(worst, self._stream(leg, cfg, slow))
                self.last_cmd_q = np.array(leg.q_to, float)
                self.grip_cmd = float(leg.grip_to)
        except Contact as exc:
            self._hold('contact: %s' % exc)
            if slow:
                return {'contact': str(exc)}               # expected near the table: held, no operator needed
            raise Fault('unexpected contact, holding: %s' % exc) from exc
        except BaseException as exc:
            self._hold('%s: %s' % (type(exc).__name__, exc))
            raise Fault('stopped and holding: %s' % exc) from exc
        finally:
            self.io.learning = False
            self.io.judge_from = math.inf
        return {'max_lag_deg': round(worst, 2)}

    def _stream(self, leg, cfg, slow):
        """Send one leg and watch how far each joint lags behind. Returns the worst lag, deg."""
        deg = math.degrees(self.pkg.RAD_PER_TICK)
        period = 1.0 / cfg['motion']['command_rate_hz']
        hard = cfg['motion']['max_tracking_error_deg']

        def lags(cmd):
            got = self.io.read_ticks()
            return {n: abs(got[n] - c) * deg for n, c in cmd.items() if n != 'gripper'}

        start = lags(leg.waypoints_ticks[0])
        worst, over = 0.0, 0

        def check(cmd):
            nonlocal worst, over
            now = lags(cmd)
            name = max(now, key=now.get)
            worst = max(worst, now[name])
            if now[name] > hard:
                raise Contact('%s is stalled, %.1f deg behind' % (name, now[name]))
            extra = max(now, key=lambda n: now[n] - start[n])
            over = over + 1 if slow and now[extra] - start[extra] > CONTACT_LAG_DEG else 0
            if over >= 3:
                raise Contact('%s lags %.1f deg more than at the start' % (extra, now[extra] - start[extra]))
            return now[name]

        t_next = time.monotonic()
        for cmd in leg.waypoints_ticks:
            if self.cancel.is_set():
                raise Fault('cancelled')
            self.io.write_goals(cmd)
            check(cmd)
            t_next += period
            time.sleep(max(0.0, t_next - time.monotonic()))
        end = time.monotonic() + cfg['motion']['settle_timeout_s']
        while check(cmd) > cfg['motion']['settle_tolerance_deg'] and time.monotonic() < end:
            if self.cancel.is_set():
                raise Fault('cancelled')
            time.sleep(period)
        return worst

    def _hold(self, why):
        self.last_cmd_q = None
        try:
            self.io.io.hold()
        finally:
            self.log(event='hold', why=why)

    # -- commands ---------------------------------------------------------------------
    def state(self):
        out = {'live': self.io.bus is not None, 'calibrated': self.cal.fully_validated,
               'why_not': self.why_not(), 'seconds_left': round(max(0.0, self.ok_until - self.clock())),
               'health': self.io.health, 'grip_cmd': self.grip_cmd}
        ticks, q, g = self.measured()
        out.update(ticks=ticks, q_deg=[round(math.degrees(v), 2) for v in q], grip=round(g, 3),
                   tcp=[round(float(v), 4) for v in self.kin.tcp_position(q)],
                   workspace=self.cfg['workspace'])
        return out

    def move(self, x, y, z, tilt_deg=None, roll_deg=None, straight=True):
        import numpy as np
        q0, g = self.start_pose()
        p0, p1 = self.kin.tcp_position(q0), np.array([x, y, z], float)
        if not np.all(np.isfinite(p1)) or not self.pkg.inside_box(p1, self.cfg['workspace']):
            raise Refused('target %s is outside the workspace box' % np.round(p1, 3).tolist())
        side = float(np.hypot(*(p1[:2] - p0[:2])))
        low = min(p0[2], p1[2]) < TRAVEL_Z_M
        if side > SIDEWAYS_M and low:
            raise Refused('sideways move of %.0f mm lower than %.0f mm above the base: go up first'
                          % (side * 1e3, TRAVEL_Z_M * 1e3))
        roll = float(q0[4]) if roll_deg is None else math.radians(roll_deg)
        kw = {'wrist_roll': roll, 'seed': np.append(q0[:4], roll)}
        r = (self.kin.solve_with_tilt_fallback(p1, **kw) if tilt_deg is None
             else self.kin.solve(p1, tilt_rad=math.radians(tilt_deg), **kw))
        if not r.ok:
            raise Refused('cannot reach %s: %s' % (np.round(p1, 3).tolist(), r.message))
        turning = abs(roll - q0[4]) > math.radians(1.0)
        if turning and low:
            raise Refused('wrist turn lower than %.0f mm above the base: go up first' % (TRAVEL_Z_M * 1e3))
        kind = 'joint' if turning or not straight else 'linear'
        res = self._run([self.pkg.Leg('move', kind, q0, r.q, g, g, False)], slow=min(p0[2], p1[2]) < LOW_Z_M)
        return self._done(res, tilt_deg=round(math.degrees(r.tilt_rad), 1))

    def ready(self):
        """Go to a safe pose above the table: the only move allowed from a folded arm."""
        import numpy as np
        q0, g = self.start_pose()
        r = self.kin.solve_with_tilt_fallback(np.array(READY), wrist_roll=0.0)
        if not r.ok:
            raise Refused('ready pose not reachable: %s' % r.message)
        return self._done(self._run([self.pkg.Leg('ready', 'joint', q0, r.q, g, g, False)], slow=False))

    def behind(self):
        """Carry what is in the jaws over the arm's own head. Opening the jaws there is a separate command."""
        import numpy as np
        q0, g = self.start_pose()
        if self.kin.tcp_position(q0)[2] < TRAVEL_Z_M:
            raise Refused('lift to %.0f mm above the base first' % (TRAVEL_Z_M * 1e3))
        q1 = np.append(np.radians(BEHIND_DEG), q0[4])
        return self._done(self._run([self.pkg.Leg('behind', 'joint', q0, q1, g, g, False)], slow=False))

    def grip(self, opening, squeeze_deg=4.0):
        """Open to a fraction, or close (0) until the jaw stalls, then keep a bounded squeeze."""
        opening = float(opening)
        if not 0.0 <= opening <= 1.0:
            raise Refused('opening must be 0..1')
        squeeze_deg = min(max(float(squeeze_deg), 0.0), MAX_SQUEEZE_DEG)
        q0, g = self.start_pose()
        closing = opening < g
        res = self._run([self.pkg.Leg('grip', 'gripper', q0, q0, g, opening, False)], slow=False)
        info = {}
        if closing and 'contact' not in res:
            try:
                info = self._settle_jaw(opening, squeeze_deg)
            except BaseException as exc:
                self._hold('%s: %s' % (type(exc).__name__, exc))
                raise Fault('stopped and holding: %s' % exc) from exc
        return self._done(res, **info)

    def _settle_jaw(self, opening, squeeze_deg):
        rad = self.pkg.RAD_PER_TICK
        cmd = self.cal.gripper.to_ticks(opening)
        last, still = self.io.read_ticks()['gripper'], time.monotonic()
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            if self.cancel.is_set():
                raise Fault('cancelled')
            time.sleep(0.02)
            now = self.io.read_ticks()['gripper']
            if abs(now - last) > 3:
                last, still = now, time.monotonic()
            elif time.monotonic() - still > 0.3:
                break
        gap_deg = math.degrees(abs(last - cmd) * rad)
        held = gap_deg > self.cfg['gripper']['stall_gap_deg']
        if held:
            # Keep commanding a little further than the jaw got, so the squeeze survives the lift.
            sign = 1 if cmd > last else -1
            keep = last + sign * min(abs(last - cmd), int(math.radians(squeeze_deg) / rad))
            self.grip_cmd = min(max(self.cal.gripper.to_fraction(keep), 0.0), 1.0)
            goals = self.cal.q_to_ticks(self.last_cmd_q)
            goals['gripper'] = self.cal.gripper.to_ticks(self.grip_cmd)
            self.io.write_goals(goals)
        return {'stalled_on_something': held, 'gap_deg': round(gap_deg, 1)}

    def _done(self, res, **extra):
        return {'ok': True, **res, **extra, 'state': self.state()}

    COMMANDS = {'move': ('x', 'y', 'z', 'tilt_deg', 'roll_deg', 'straight'), 'ready': (), 'behind': (),
                'grip': ('opening', 'squeeze_deg')}

    def call(self, name, args):
        """Run one command; always returns a dict and always logs it."""
        if name not in self.COMMANDS or not isinstance(args, dict) or set(args) - set(self.COMMANDS[name]):
            return {'ok': False, 'refused': 'unknown command or argument'}
        if not self.busy.acquire(blocking=False):
            return {'ok': False, 'refused': 'another command is running'}
        try:
            no = self.why_not()
            if no:
                out = {'ok': False, 'refused': no}
            else:
                out = getattr(self, name)(**args)
        except Refused as exc:
            out = {'ok': False, 'refused': str(exc)}
        except (TypeError, ValueError) as exc:
            out = {'ok': False, 'refused': 'bad argument: %s' % exc}
        except Exception as exc:  # any fault, bus error included: hold and wait for the operator
            self.stop('fault: %s' % exc)
            try:
                self._hold('fault')
            except Exception as again:
                exc = '%s; HOLD FAILED (%s): use the 12 V switch' % (exc, again)
            out = {'ok': False, 'fault': str(exc)}
            print('\n*** FAULT: %s\n*** Check the arm, then type ok to continue or quit.' % exc, flush=True)
        finally:
            self.busy.release()
        self.log(command=name, args=args, out=out)
        return out


def make_handler(ses, code):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def _send(self, status, body):
            b = json.dumps(body, default=float).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def _allowed(self):
            return hmac.compare_digest(self.headers.get('X-Session-Code', ''), code)

        def do_GET(self):
            if not self._allowed():
                return self._send(403, {'error': 'wrong or missing X-Session-Code'})
            if self.path != '/state':
                return self._send(404, {'error': 'not found'})
            try:
                self._send(200, ses.state())
            except Exception as exc:
                self._send(500, {'error': str(exc)})

        def do_POST(self):
            if self.path == '/stop':                       # stopping never needs the code
                ses.stop('stop requested by the helper')
                return self._send(200, {'ok': True})
            if not self._allowed():
                return self._send(403, {'error': 'wrong or missing X-Session-Code'})
            try:
                n = min(int(self.headers.get('Content-Length', 0)), 4096)
                args = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                return self._send(400, {'error': 'bad JSON'})
            self._send(200, ses.call(self.path.lstrip('/'), args))

    return Handler


def load_package(path):
    """Import Christopher's package and collect the few names used here."""
    sys.path.insert(0, str(path))
    from types import SimpleNamespace
    from so101_pickup import arm_io, config, joints, kinematics, planner
    return SimpleNamespace(
        config=config, arm_io=arm_io, joints=joints, kinematics=kinematics,
        PlanError=planner.PlanError, Leg=planner.Leg, PickupPlan=planner.PickupPlan,
        interpolate_leg=planner.interpolate_leg, preflight=planner.preflight, inside_box=planner.inside_box,
        RAD_PER_TICK=joints.RAD_PER_TICK)


def live_problems(root, cal):
    """Reasons the real arm may not be used yet. Reads the gates, never writes them."""
    cfg = tomllib.loads((Path(root) / 'config/settings.toml').read_text(encoding='utf-8'))
    out = ['[physical] %s is not true' % k for k, v in cfg['physical'].items() if v is not True]
    if len(cfg['physical']) < 4:
        out.append('[physical] gates are missing')
    if cal is None:
        out.append('no joint calibration file')
    return out


def sim_calibration(pkg):
    """Nominal calibration for the simulated arm only."""
    j = {n: pkg.joints.JointCal(n, i + 1, 2048, 1, 600, 3500, True) for i, n in enumerate(pkg.config.ARM_JOINTS)}
    return pkg.joints.ArmCalibration(j, pkg.joints.GripperCal(6, 2040, 3300, True), 'simulated', '')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--so101', required=True, type=Path)
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--minutes', type=float, default=60.0)
    ap.add_argument('--port', type=int, default=8095)
    a = ap.parse_args()
    minutes = min(max(a.minutes, 1.0), 120.0)
    pkg = load_package(a.so101.resolve())
    cfg = pkg.config.load_config()
    kin = pkg.kinematics.SO101Kinematics(cfg['paths']['urdf'])
    ids = {n: cfg['joints'][n]['id'] for n in pkg.config.JOINT_ORDER}
    cal_file = Path(cfg['paths']['calibration_dir']) / 'joints.json'
    cal = pkg.joints.ArmCalibration.load(cal_file) if cal_file.exists() else None
    bus = None
    if a.live:
        problems = live_problems(a.so101, cal)
        if problems:
            raise SystemExit('LIVE refused:\n  - ' + '\n  - '.join(problems))
        print('This lends the REAL arm to a remote helper for up to %d minutes.\nBase clamped, area clear, hand near '
              'the 12 V switch. The arm will stiffen where it is.' % minutes)
        if input("Type '%s' to continue: " % PHRASE).strip() != PHRASE:
            raise SystemExit('not started')
        from so101_pickup.feetech import FeetechBus
        bus = FeetechBus(cfg['bus']['port'], cfg['bus']['baudrate'])       # refuses unless the lock is open
        io = pkg.arm_io.ServoIO(bus, ids)
        io.configure(cfg['motion']['arm_torque_limit'], cfg['motion']['gripper_torque_limit'],
                     cfg['motion']['servo_accel'])
    else:
        cal = cal or sim_calibration(pkg)
        q = kin.solve_with_tilt_fallback(READY, wrist_roll=0.0).q
        start = cal.q_to_ticks(q)
        start['gripper'] = cal.gripper.to_ticks(0.2)
        io = pkg.arm_io.SimIO(ids, start)
    log_path = Path(cfg['paths']['log_dir']) / time.strftime('arm_session_%Y%m%d_%H%M%S.jsonl')
    ses = Session(pkg, io, cal, kin, cfg, bus, log_path)
    ses.end_at = ses.clock() + 60 * minutes
    ses.io.check_all()
    io.engage()
    code = '%06d' % secrets.randbelow(10 ** 6)
    srv = ThreadingHTTPServer(('127.0.0.1', a.port), make_handler(ses, code))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    ses.log(event='start', live=a.live, minutes=minutes)
    print('\n%s session on port %d.  SESSION CODE: %s\nEnter = STOP    ok = allow 10 minutes    quit = end\n'
          % ('LIVE' if a.live else 'SIMULATED', a.port, code), flush=True)
    try:
        while ses.clock() < ses.end_at:
            line = input('> ').strip().lower()
            if line == 'quit':
                break
            if line == 'ok':
                ses.grant()
                print('allowed for 10 minutes')
            else:
                ses.stop('operator')
                print('STOPPED and holding. Type ok to resume.')
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        ses.ended = True
        ses.stop('session ended')
        srv.shutdown()
        with ses.busy:                                     # a running command holds by itself first
            try:
                ses._hold('session ended')
            finally:
                if bus:
                    bus.close()
        print('\nSession ended. The arm is HOLDING with torque on. Support it, then release it with\n'
              '  scripts/arm_tool.py release --execute' if bus else '\nPractice session ended. The arm was not used.')


if __name__ == '__main__':
    main()
