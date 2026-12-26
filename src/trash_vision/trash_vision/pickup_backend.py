"""Arm backend on Christopher's motor code (folder so101_pickup in this repo).

This is the code that moved the real arm on Dec 24, 2026. It needs, and only
reads, his safety settings: the motor lock (config/settings.toml plus a short
unlock file), the four [physical] checks and a VALIDATED joint calibration.
A person sets those; no program does. Poses are degrees plus a jaw value of
0 (closed) to 100 (open), the same as the LeRobot backend.
"""
import math
from pathlib import Path
import sys

MAX_TEMP_C = 55


def load_package(folder):
    """Import so101_pickup from its folder and return (arm_io, joints)."""
    root = Path(folder).expanduser().resolve()
    if not (root / 'so101_pickup' / 'arm_io.py').is_file():
        raise RuntimeError('no so101_pickup package in %s' % root)
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from so101_pickup import arm_io, joints
    return arm_io, joints


def refusals(settings, cal):
    """Return why the real arm may not be used, empty if it may."""
    gates = settings.get('physical', {})
    out = ['[physical] %s is not true' % k
           for k, v in gates.items() if v is not True]
    if len(gates) < 4:
        out.append('[physical] checks are missing')
    if cal is None:
        out.append('no joint calibration file')
    elif not cal.fully_validated:
        out.append('joint calibration not validated (verify_fk.py, 9 dots)')
    return out


class PickupBackend:
    """read / write / close on a so101_pickup ServoIO (or SimIO in tests)."""

    def __init__(self, io, cal, bus=None):
        """Take over an arm that already holds its position."""
        self.io = io
        self.cal = cal
        self.bus = bus
        self._names = list(io.ids)
        self._next = 0
        self._hot = {}

    @classmethod
    def open(cls, folder):
        """Connect to the real arm; raise RuntimeError with every refusal."""
        import tomllib
        arm_io, joints = load_package(folder)
        root = Path(folder).expanduser().resolve()
        with open(root / 'config' / 'settings.toml', 'rb') as fh:
            cfg = tomllib.load(fh)
        path = Path(cfg['paths']['calibration_dir']) / 'joints.json'
        cal = joints.ArmCalibration.load(path) if path.exists() else None
        why = refusals(cfg, cal)
        if why:
            raise RuntimeError('arm refused: ' + '; '.join(why))
        from so101_pickup.feetech import FeetechBus
        bus = FeetechBus(cfg['bus']['port'], cfg['bus']['baudrate'])
        ids = {n: j['id'] for n, j in cfg['joints'].items()}
        io = arm_io.ServoIO(bus, ids)
        motion = cfg['motion']
        io.configure(motion['arm_torque_limit'],
                     motion['gripper_torque_limit'], motion['servo_accel'])
        io.engage()                     # hold where it is, then torque on
        return cls(io, cal, bus)

    def read(self):
        """Return five joint angles (degrees) and the jaw (0 to 100)."""
        ticks = self.io.read_ticks()
        jaw = 100.0 * self.cal.gripper.to_fraction(ticks['gripper'])
        return [math.degrees(q) for q in self.cal.ticks_to_q(ticks)] + [jaw]

    def write(self, pose):
        """Command a pose; raise if it is outside the calibrated range."""
        self._check_next_servo()
        ticks = self.cal.q_to_ticks([math.radians(v) for v in pose[:5]])
        ticks['gripper'] = self.cal.gripper.to_ticks(pose[5] / 100.0)
        errors = self.cal.check_ticks(ticks)
        if errors:
            raise RuntimeError('; '.join(errors))
        self.io.write_goals(ticks)

    def _check_next_servo(self):
        """Look at one motor per command: heat (3 readings) and faults."""
        if self.bus is None:
            return
        name = self._names[self._next % len(self._names)]
        self._next += 1
        data = self.bus.read(self.io.ids[name], 60, 11)
        temp, status = data[3], data[5]
        self._hot[name] = self._hot.get(name, 0) + 1 \
            if temp >= MAX_TEMP_C else 0
        if self._hot[name] >= 3:
            raise RuntimeError('%s is %d C' % (name, temp))
        # Overload (0x20) is normal for a jaw that holds something.
        if status and not (name == 'gripper' and status == 0x20):
            raise RuntimeError('%s reports fault 0x%02x' % (name, status))

    def close(self):
        """Close the port. The arm KEEPS HOLDING: support it, then 12 V off."""
        if self.bus is not None:
            self.bus.close()
