"""Talk to the Pico without ROS: the motor bench test and encoder counting.

Runs the wheels open loop (kp = ki = 0), so a duty can be asked for before the
encoders are known. The Pico stops by itself 0.5 s after this program dies.
"""
import contextlib
import threading
import time

from trash_vision import pico_bridge_logic as pbl
from trash_vision import pico_protocol as pp

SIDES = ('left', 'right')
SEND_S = 0.05


def open_loop_params(params):
    """The pico_bridge values with duty (0..1) in place of wheel speed."""
    out = dict(params)
    out.update(ticks_per_rev=1.0, wheel_radius_m=1.0, track_width_m=1.0,
               max_wheel_speed_mps=1.0, max_accel_mps2=100.0, min_duty=0.0,
               kp=0.0, ki=0.0, invert_left=False, invert_right=False,
               pico_cmd_timeout_s=0.5)
    return out


class PicoMotors:
    """Both motor channels and encoders on the Pico."""

    def __init__(self, params, port=None, background=True):
        """Open the serial port (or use the given one) and set it up."""
        if port is None:
            import serial
            port = serial.Serial(params['serial_port'],
                                 int(params.get('serial_baud', 115200)),
                                 timeout=0)
        self._port = port
        self._buf = b''
        self._duty = [0.0, 0.0]
        self._ticks = None
        self.events = []
        self._lock = threading.Lock()
        self._session = pbl.BridgeSession(self._write, open_loop_params(params))
        self._session.start()
        self._stop = threading.Event()
        self._thread = None
        if background:
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()

    def _write(self, line):
        self._port.write((line + '\n').encode('ascii'))

    def step(self):
        """Send the duty and take in what the Pico said."""
        with self._lock:
            self._write(pp.cmd_velocity(*self._duty))
            self._buf += self._port.read(4096)
            *lines, self._buf = self._buf.split(b'\n')
            for raw in lines:
                line = raw.decode('ascii', errors='ignore')
                self._session.on_line(line)
                with contextlib.suppress(ValueError):
                    name, args = pp.decode(line)
                    if name == 'T' and len(args) == 6:
                        self._ticks = (int(args[1]), int(args[2]))
            self.events += self._session.events
            self._session.events.clear()

    def _loop(self):
        while not self._stop.is_set():
            try:
                self.step()
            except Exception as exc:
                self.events.append('serial port: %s' % exc)
                return
            time.sleep(SEND_S)

    def wait_ready(self, timeout_s=3.0):
        """Return True when encoder counts arrive from a configured Pico."""
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if self._ticks is not None and \
                    not self._session.flags & pp.FLAG_UNCONFIGURED:
                return True
            time.sleep(SEND_S)
        return False

    def set(self, side, duty, forward):
        """Set the duty of one side; it is sent within 50 ms."""
        with self._lock:
            self._duty[SIDES.index(side)] = duty if forward else -duty

    def counts(self, side):
        """Signed encoder count, or None before the first telemetry."""
        return None if self._ticks is None else self._ticks[SIDES.index(side)]

    def off(self):
        """Zero both sides now."""
        with self._lock:
            self._duty = [0.0, 0.0]
            self._write(pp.cmd_velocity(0.0, 0.0))

    def close(self):
        """Stop the wheels and release the port."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)
        with contextlib.suppress(Exception):
            self._write(pp.cmd_velocity(0.0, 0.0))
            self._write(pp.cmd_stop())
        with contextlib.suppress(Exception):
            self._port.close()
