"""Servo I/O in raw ticks: real (FeetechBus) or simulated, behind one interface.

Safety rules enforced here (both implementations):
- `engage()` reads present positions and writes them as goals BEFORE enabling torque.
- Nothing here ever disables torque implicitly. `release()` exists for explicit
  operator use only and is not called by the executor or by cancellation.
- `hold()` re-reads present positions and commands them: this is the cancellation
  response ("stop further motion and hold where the arm actually is").
"""
from __future__ import annotations

import time

from . import feetech as ft


class ServoIO:
    def __init__(self, bus: ft.FeetechBus, ids: dict[str, int]):
        self.bus = bus
        self.ids = ids

    def read_ticks(self) -> dict[str, int]:
        return {n: self.bus.present_position(i) for n, i in self.ids.items()}

    def read_loads(self) -> dict[str, int]:
        return {n: self.bus.present_load(i) for n, i in self.ids.items()}

    def write_goals(self, goals: dict[str, int]) -> None:
        self.bus.sync_write_positions({self.ids[n]: int(t) for n, t in goals.items()})

    def configure(self, arm_torque_limit: int, gripper_torque_limit: int, accel: int) -> None:
        """RAM-only settings (addresses >= 40). EEPROM untouched."""
        for n, i in self.ids.items():
            self.bus.write_u16(i, ft.ADDR_TORQUE_LIMIT, gripper_torque_limit if n == "gripper" else arm_torque_limit)
            self.bus.write_u8(i, ft.ADDR_ACCEL, accel)

    def engage(self) -> dict[str, int]:
        present = self.read_ticks()
        for n, i in self.ids.items():
            self.bus.write_u16(i, ft.ADDR_GOAL_POSITION, present[n])
        for i in self.ids.values():
            self.bus.write_u8(i, ft.ADDR_TORQUE_ENABLE, 1)
        return present

    def hold(self) -> dict[str, int]:
        present = self.read_ticks()
        self.write_goals(present)
        return present

    def torque_enabled(self) -> dict[str, bool]:
        return {n: bool(self.bus.read_u8(i, ft.ADDR_TORQUE_ENABLE)) for n, i in self.ids.items()}

    def release(self) -> None:  # explicit operator action only
        for i in self.ids.values():
            self.bus.write_u8(i, ft.ADDR_TORQUE_ENABLE, 0)


class SimIO:
    """First-order-lag servo model for dry runs and tests. Optional obstacle on the
    gripper (stall at `gripper_block_ticks`) and an optional joint that lags/sticks."""

    def __init__(self, ids: dict[str, int], start: dict[str, int], tau_s: float = 0.05,
                 gripper_block_ticks: int | None = None, stuck_joint: str | None = None):
        self.ids = ids
        self.pos = {n: float(t) for n, t in start.items()}
        self.goal = dict(self.pos)
        self.tau = tau_s
        self.t = time.monotonic()
        self.torque = {n: False for n in ids}
        self.gripper_block = gripper_block_ticks
        self.stuck = stuck_joint
        self.log: list[dict[str, int]] = []

    def _advance(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        a = min(1.0, dt / self.tau) if self.tau > 0 else 1.0
        for n in self.pos:
            if not self.torque[n] or n == self.stuck:
                continue
            target = self.goal[n]
            if n == "gripper" and self.gripper_block is not None:
                target = max(target, self.gripper_block)  # jaw stops on the object
            self.pos[n] += a * (target - self.pos[n])

    def read_ticks(self):
        self._advance()
        return {n: int(round(v)) for n, v in self.pos.items()}

    def read_loads(self):
        return {n: 0 for n in self.pos}

    def write_goals(self, goals):
        self._advance()
        self.goal.update({n: float(t) for n, t in goals.items()})
        self.log.append({n: int(t) for n, t in goals.items()})

    def configure(self, *a, **k):
        pass

    def engage(self):
        present = self.read_ticks()
        self.goal = {n: float(t) for n, t in present.items()}
        self.torque = {n: True for n in self.ids}
        return present

    def hold(self):
        present = self.read_ticks()
        self.write_goals(present)
        return present

    def torque_enabled(self):
        return dict(self.torque)

    def release(self):
        self.torque = {n: False for n in self.ids}
