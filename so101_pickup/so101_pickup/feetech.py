"""Minimal Feetech STS/SMS (STS3215) serial protocol over pyserial.

Only what the pickup demo needs: ping, read, write, sync-write of goal positions.
Units here are raw encoder ticks (0..4095, 4096 per revolution) and raw register
values. Conversion to joint angles lives in joints.py, never here.

EEPROM is never written by this module: `write()` refuses any address below
EEPROM_END unless the caller explicitly passes allow_eeprom=True, and nothing in
this project does.
"""

from __future__ import annotations

import fcntl
import os
import threading
import time
from dataclasses import dataclass

from .hardware_lock import require_unlocked

# Control table (STS3215, memory map "SMS_STS").
ADDR_ID = 5
ADDR_MIN_ANGLE = 9
ADDR_MAX_ANGLE = 11
ADDR_MAX_TORQUE = 16
ADDR_HOMING_OFFSET = 31  # "Ofs", sign bit 11
ADDR_MODE = 33
ADDR_TORQUE_ENABLE = 40
ADDR_ACCEL = 41
ADDR_GOAL_POSITION = 42
ADDR_GOAL_TIME = 44
ADDR_GOAL_SPEED = 46
ADDR_TORQUE_LIMIT = 48
ADDR_LOCK = 55
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_SPEED = 58
ADDR_PRESENT_LOAD = 60
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_STATUS = 65
ADDR_MOVING = 66
ADDR_PRESENT_CURRENT = 69
EEPROM_END = 40  # addresses < 40 are EEPROM on STS3215

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83

TICKS_PER_REV = 4096


class BusError(Exception):
    pass


def decode_signed(value: int, sign_bit: int) -> int:
    """Feetech sign-magnitude: bit `sign_bit` is the sign, lower bits magnitude."""
    mag = value & ((1 << sign_bit) - 1)
    return -mag if value & (1 << sign_bit) else mag


def checksum(body: bytes) -> int:
    return (~sum(body)) & 0xFF


def build_packet(servo_id: int, instruction: int, params: bytes = b"") -> bytes:
    body = bytes([servo_id, len(params) + 2, instruction]) + params
    return b"\xff\xff" + body + bytes([checksum(body)])


@dataclass
class Status:
    servo_id: int
    error: int
    params: bytes


class FeetechBus:
    """Exclusive owner of one serial port. Thread-safe per transaction.

    An advisory flock on a lock file enforces "one owner of the serial bus" across
    processes: a second FeetechBus on the same port raises instead of interleaving
    packets with the first.
    """

    def __init__(self, port: str, baudrate: int = 1_000_000, timeout: float = 0.02,
                 lock_dir: str = "/tmp"):
        require_unlocked(port)  # fail-closed; must stay the first statement
        import serial  # only after the lock: simulation and tests never load it

        self.port = port
        lock_path = os.path.join(lock_dir, "so101_bus_" + os.path.basename(port) + ".lock")
        self._lock_fd = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o644)
        try:
            fcntl.flock(self._lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            os.close(self._lock_fd)
            raise BusError(f"{port} is already owned by another process ({lock_path})") from exc
        os.ftruncate(self._lock_fd, 0)
        os.write(self._lock_fd, f"{os.getpid()}\n".encode())
        self._ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        self._mutex = threading.Lock()

    def close(self) -> None:
        try:
            self._ser.close()
        finally:
            fcntl.flock(self._lock_fd, fcntl.LOCK_UN)
            os.close(self._lock_fd)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # -- transport -----------------------------------------------------------------
    def _read_status(self, expected_id: int) -> Status:
        deadline = time.monotonic() + 0.05
        buf = b""
        while time.monotonic() < deadline:
            buf += self._ser.read(max(1, self._ser.in_waiting))
            start = buf.find(b"\xff\xff")
            if start < 0 or len(buf) < start + 4:
                continue
            length = buf[start + 3]
            end = start + 4 + length
            if len(buf) < end:
                continue
            pkt = buf[start:end]
            body = pkt[2:-1]
            if checksum(body) != pkt[-1]:
                raise BusError(f"checksum mismatch from id {expected_id}: {pkt.hex()}")
            sid, _, err = body[0], body[1], body[2]
            if sid != expected_id:
                buf = buf[end:]
                continue
            return Status(sid, err, bytes(body[3:]))
        raise BusError(f"no status packet from id {expected_id}")

    def _txrx(self, servo_id: int, instruction: int, params: bytes = b"", retries: int = 2) -> Status:
        last: Exception | None = None
        for _ in range(retries + 1):
            with self._mutex:
                self._ser.reset_input_buffer()
                self._ser.write(build_packet(servo_id, instruction, params))
                self._ser.flush()
                try:
                    return self._read_status(servo_id)
                except BusError as exc:
                    last = exc
        raise last  # type: ignore[misc]

    # -- API -----------------------------------------------------------------------
    def ping(self, servo_id: int) -> bool:
        try:
            self._txrx(servo_id, INST_PING)
            return True
        except BusError:
            return False

    def read(self, servo_id: int, addr: int, length: int) -> bytes:
        st = self._txrx(servo_id, INST_READ, bytes([addr, length]))
        if len(st.params) != length:
            raise BusError(f"id {servo_id}: short read at {addr}: {st.params.hex()}")
        return st.params

    def read_u8(self, servo_id: int, addr: int) -> int:
        return self.read(servo_id, addr, 1)[0]

    def read_u16(self, servo_id: int, addr: int) -> int:
        b = self.read(servo_id, addr, 2)
        return b[0] | (b[1] << 8)

    def write(self, servo_id: int, addr: int, data: bytes, allow_eeprom: bool = False) -> None:
        if addr < EEPROM_END and not allow_eeprom:
            raise BusError(f"refusing EEPROM write to address {addr}")
        st = self._txrx(servo_id, INST_WRITE, bytes([addr]) + data)
        if st.error & ~0x20:  # bit 5 (overload) is reported separately via status
            raise BusError(f"id {servo_id}: write error flags 0x{st.error:02x}")

    def write_u8(self, servo_id: int, addr: int, value: int) -> None:
        self.write(servo_id, addr, bytes([value & 0xFF]))

    def write_u16(self, servo_id: int, addr: int, value: int) -> None:
        self.write(servo_id, addr, bytes([value & 0xFF, (value >> 8) & 0xFF]))

    def sync_write_positions(self, goals: dict[int, int]) -> None:
        """One broadcast packet for all goal positions (no status reply)."""
        params = bytearray([ADDR_GOAL_POSITION, 2])
        for sid, ticks in goals.items():
            if not 0 <= ticks < TICKS_PER_REV:
                raise BusError(f"id {sid}: goal {ticks} outside 0..4095")
            params += bytes([sid, ticks & 0xFF, (ticks >> 8) & 0xFF])
        with self._mutex:
            self._ser.write(build_packet(0xFE, INST_SYNC_WRITE, bytes(params)))
            self._ser.flush()

    # -- convenience reads -----------------------------------------------------------
    def present_position(self, servo_id: int) -> int:
        return decode_signed(self.read_u16(servo_id, ADDR_PRESENT_POSITION), 15)

    def present_load(self, servo_id: int) -> int:
        return decode_signed(self.read_u16(servo_id, ADDR_PRESENT_LOAD), 10)

    def snapshot(self, servo_id: int) -> dict:
        """Everything worth logging about one servo; read-only."""
        ram = self.read(servo_id, ADDR_TORQUE_ENABLE, 31)  # 40..70

        def u16(addr):
            i = addr - ADDR_TORQUE_ENABLE
            return ram[i] | (ram[i + 1] << 8)

        eeprom = self.read(servo_id, ADDR_MIN_ANGLE, 4)
        return {
            "id": servo_id,
            "min_angle_limit": eeprom[0] | (eeprom[1] << 8),
            "max_angle_limit": eeprom[2] | (eeprom[3] << 8),
            "homing_offset": decode_signed(self.read_u16(servo_id, ADDR_HOMING_OFFSET), 11),
            "mode": self.read_u8(servo_id, ADDR_MODE),
            "max_torque_eeprom": self.read_u16(servo_id, ADDR_MAX_TORQUE),
            "torque_enable": ram[0],
            "acceleration": ram[1],
            "goal_position": u16(ADDR_GOAL_POSITION),
            "goal_speed": u16(ADDR_GOAL_SPEED),
            "torque_limit": u16(ADDR_TORQUE_LIMIT),
            "lock": ram[ADDR_LOCK - ADDR_TORQUE_ENABLE],
            "present_position": decode_signed(u16(ADDR_PRESENT_POSITION), 15),
            "present_speed": decode_signed(u16(ADDR_PRESENT_SPEED), 15),
            "present_load": decode_signed(u16(ADDR_PRESENT_LOAD), 10),
            "voltage_v": ram[ADDR_PRESENT_VOLTAGE - ADDR_TORQUE_ENABLE] / 10.0,
            "temperature_c": ram[ADDR_PRESENT_TEMPERATURE - ADDR_TORQUE_ENABLE],
            "status": ram[ADDR_STATUS - ADDR_TORQUE_ENABLE],
            "moving": ram[ADDR_MOVING - ADDR_TORQUE_ENABLE],
            "present_current": decode_signed(u16(ADDR_PRESENT_CURRENT), 15),
        }
