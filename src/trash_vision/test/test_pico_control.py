"""Tests for the Pico wheel controller and the firmware app."""
import pico_fakes
from pico_fakes import FakeLink, PARAMS

from trash_vision import pico_bridge_logic as pbl
from trash_vision import pico_protocol as pp

import app  # firmware (path added by pico_fakes)
import control


def _cfg(**over):
    cfg = dict(zip(pp.CFG_FIELDS, [
        1000.0, 0.06, 0.5, 1.0, 0.0, 0.5, 1.0, 500, False, False, False,
        False]))
    cfg.update(over)
    return cfg


def test_decoder_counts_both_directions():
    """Check: quadrature decoder counts up and down."""
    dec = control.QuadratureDecoder(0, 0)
    for a, b in ((1, 0), (1, 1), (0, 1), (0, 0)):
        dec.update(a, b)
    assert dec.count == 4
    for a, b in ((0, 1), (1, 1), (1, 0), (0, 0)):
        dec.update(a, b)
    assert dec.count == 0


def test_slew_limits_step():
    """Check: slew moves at most max_rate * dt."""
    assert control.slew(0.0, 1.0, 1.0, 0.1) == 0.1
    assert control.slew(0.0, -1.0, 1.0, 0.1) == -0.1
    assert control.slew(0.95, 1.0, 1.0, 0.1) == 1.0


def test_wheel_limit_keeps_the_arc():
    """Check: both wheels scale together."""
    left, right = control.limit_wheel_speeds(0.2, 1.0, 0.5)
    assert right == 0.5 and abs(left - 0.1) < 1e-9


def test_unconfigured_controller_outputs_zero():
    """Check: nothing moves before CFG arrives."""
    ctrl = control.WheelController()
    ctrl.set_target(0.3, 0.3, 0)
    assert ctrl.update(0, 0, 20) == [(0.0, True), (0.0, True)]


def test_controller_reaches_target_speed_on_plant():
    """Check: closed loop settles near the commanded speed."""
    hw = pico_fakes.FakeHardware()
    ctrl = control.WheelController()
    ctrl.configure(_cfg())
    now = 0
    ctrl.set_target(0.3, 0.3, now)
    for _ in range(300):
        now += 20
        ctrl.set_target(0.3, 0.3, now)
        out = ctrl.update(*hw.read_counts(), now)
        for side in (0, 1):
            hw.set_motor(side, *out[side])
        hw.advance(0.02)
    assert abs(hw.speed[0] - 0.3) < 0.03
    assert abs(ctrl.speeds[1] - 0.3) < 0.05


def test_watchdog_stops_wheels_when_commands_stop():
    """Check: no command for the timeout zeroes the target and flags it."""
    link = FakeLink()
    for line in pbl.build_setup_lines(PARAMS):
        link.write(line)
    link.write(pp.cmd_velocity(0.3, 0.3))
    link.run(1.0, on_step=lambda: None)
    assert link.pico.ctrl.watchdog
    assert abs(link.hw.speed[0]) < 0.02
    flags = pp.decode(link.drain()[-1])[1][5]
    assert flags & pp.FLAG_WATCHDOG


def test_new_command_clears_watchdog():
    """Check: a fresh V line re-arms the wheels."""
    link = FakeLink()
    for line in pbl.build_setup_lines(PARAMS):
        link.write(line)
    link.run(1.0)
    link.write(pp.cmd_velocity(0.2, 0.2))
    assert not link.pico.ctrl.watchdog


def test_velocity_before_setup_is_refused():
    """Check: V without PINS/CFG gives NOT_CONFIGURED and no motion."""
    link = FakeLink()
    link.drain()
    link.write(pp.cmd_velocity(0.3, 0.3))
    replies = [pp.decode(x) for x in link.drain()]
    assert ('ERR', ['NOT_CONFIGURED']) in replies
    link.run(0.2)
    assert link.hw.duty == [0.0, 0.0]
    flags = pp.decode(link.drain()[-1])[1][5]
    assert flags & pp.FLAG_UNCONFIGURED


def test_pin_checks():
    """Check: bad or duplicate pins are refused with a clear code."""
    assert app.pins_error([2, 3, 4, 5, 6, 7, 8, 9]) is None
    assert app.pins_error([2, 3, 4]) == 'BAD_PINS'
    assert app.pins_error([-1] * 8) == 'BAD_PINS'
    assert app.pins_error([2, 3, 4, 5, 6, 7, 8, 23]) == 'BAD_PINS'
    assert app.pins_error([2, 2, 4, 5, 6, 7, 8, 9]) == 'PIN_CONFLICT'


def test_pin_setup_failure_sets_fault_flag():
    """Check: a GPIO error is reported and flagged."""
    link = FakeLink()
    link.hw.fail_pins = True
    link.drain()
    link.write(pp.cmd_pins([2, 3, 4, 5, 6, 7, 8, 9]))
    assert ('ERR', ['PIN_SETUP_FAILED']) in [
        pp.decode(x) for x in link.drain()]
    assert link.pico.flags() & pp.FLAG_FAULT


def test_corrupted_and_unknown_lines_get_errors():
    """Check: the app answers bad input and keeps running."""
    link = FakeLink()
    link.drain()
    link.write('V 0.1 0.1*00')
    link.write(pp.encode('FOO', 1))
    codes = [pp.decode(x)[1][0] for x in link.drain()]
    assert codes == ['BAD_LINE', 'UNKNOWN_CMD']


def test_bad_cfg_values_refused():
    """Check: zero ticks_per_rev is not accepted."""
    link = FakeLink()
    link.drain()
    values = [0.0, 0.06, 0.5, 1.0, 0.0, 0.5, 1.0, 500, 0, 0, 0, 0]
    link.write(pp.cmd_cfg(*values))
    assert ('ERR', ['BAD_CFG']) in [pp.decode(x) for x in link.drain()]
    assert not link.pico.ctrl.configured


def test_stop_command_zeroes_target():
    """Check: STOP takes effect on the next step."""
    link = FakeLink()
    for line in pbl.build_setup_lines(PARAMS):
        link.write(line)
    link.write(pp.cmd_velocity(0.3, 0.3))
    link.write(pp.cmd_stop())
    assert link.pico.ctrl.target == [0.0, 0.0]


def test_encoder_inversion_flips_ticks_and_motor_direction():
    """Check: invert flags change the reported ticks and DIR output."""
    ctrl = control.WheelController()
    ctrl.configure(_cfg(invert_enc_left=True, invert_left=True))
    ctrl.set_target(0.2, 0.2, 0)
    ctrl.update(0, 0, 20)
    out = ctrl.update(1, 1, 40)
    assert ctrl.ticks == [-1, 1]
    assert out[0][1] is False and out[1][1] is True


# --- dead encoder, wrong sign, stuck motor (audit H2) ------------------------

def _drive(link, speed, seconds):
    link.write(pp.cmd_velocity(speed, speed))
    link.run(seconds, on_step=lambda: link.write(
        pp.cmd_velocity(speed, speed)))


def _ready(hw=None, **over):
    link = FakeLink(hw)
    for line in pbl.build_setup_lines(dict(PARAMS, **over)):
        link.write(line)
    return link


def _flags(link):
    return pp.decode(link.drain()[-1])[1][5]


class DeadLeftEncoder(pico_fakes.FakeHardware):
    """The left encoder is unplugged."""

    def read_counts(self):
        """Left never changes."""
        return 0, int(self.counts[1])


def test_dead_encoder_stops_both_wheels():
    """Check: the wheel does not run away, and the flag says why."""
    link = _ready(DeadLeftEncoder())
    top = [0.0]

    def step():
        link.write(pp.cmd_velocity(0.10, 0.10))
        top[0] = max(top[0], link.hw.speed[0])
    link.write(pp.cmd_velocity(0.10, 0.10))
    link.run(10.0, on_step=step)
    assert max(link.hw.speed) < 0.005
    assert top[0] < 0.25
    assert _flags(link) & pp.FLAG_STALL
    assert 'encoder' in pbl.describe_flags(pp.FLAG_STALL)[0]


def test_wrong_encoder_sign_stops_the_wheels():
    """Check: counts going backwards are as bad as none."""
    link = _ready(invert_enc_right=True)
    _drive(link, 0.10, 5.0)
    assert max(link.hw.speed) < 0.005
    assert _flags(link) & pp.FLAG_STALL


def test_stall_clears_on_a_stop_and_healthy_wheels_never_trip():
    """Check: zero command clears it; slow, reverse and turns are fine."""
    link = _ready(DeadLeftEncoder())
    _drive(link, 0.10, 3.0)
    _drive(link, 0.0, 0.2)
    assert not _flags(link) & pp.FLAG_STALL
    link = _ready()
    for speed in (0.03, 0.3, -0.3, 0.1, 0.0, -0.05):
        _drive(link, speed, 3.0)
        assert not _flags(link) & pp.FLAG_STALL, speed
    link.write(pp.cmd_velocity(0.0, 0.2))      # one side standing still
    link.run(3.0, on_step=lambda: link.write(pp.cmd_velocity(0.0, 0.2)))
    assert not _flags(link) & pp.FLAG_STALL


def test_pi_and_pico_use_the_same_stall_rule():
    """Check: drive_logic has the same guard as the firmware."""
    from trash_vision import drive_logic as dl
    a, b = control.StallGuard(), dl.StallGuard()
    assert control.STALL_S == dl.STALL_S
    for i in range(120):
        ticks = [0 if i > 30 else 2, 2]
        args = ([0.1, 0.1], [0.1, 0.1], ticks, 0.02)
        assert a.update(*args) == b.update(*args)
    assert a.tripped and b.tripped


# --- direct tools (bench test, encoder counting) -----------------------------

class Port:
    """A serial port with the firmware behind it."""

    def __init__(self, link):
        self.link = link

    def write(self, data):
        """Pass one line to the Pico."""
        self.link.write(data.decode('ascii').strip())

    def read(self, _n):
        """Run 50 ms and return what the Pico said."""
        self.link.run(0.06)
        return ''.join(x + '\n' for x in self.link.drain()).encode('ascii')

    def close(self):
        """Nothing to close."""


def test_direct_motor_test_runs_one_side_open_loop_and_counts():
    """Check: 20 percent duty on the left only, even without encoders."""
    from trash_vision.pico_direct import PicoMotors
    link = FakeLink(DeadLeftEncoder())
    motors = PicoMotors(PARAMS, port=Port(link), background=False)
    motors.step()
    motors.set('left', 0.2, True)
    for _ in range(40):
        motors.step()
    assert abs(link.hw.duty[0] - 0.2) < 1e-6 and link.hw.duty[1] == 0.0
    assert motors.counts('left') == 0
    motors.set('right', 0.2, False)
    for _ in range(10):
        motors.step()
    assert motors.counts('right') < 0
    motors.close()
    link.run(0.1)
    assert link.hw.duty == [0.0, 0.0]
