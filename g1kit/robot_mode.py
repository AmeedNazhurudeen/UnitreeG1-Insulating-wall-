"""Read the G1's locomotion mode (FSM id) and make sure it is Regular (501) before teleop.

Safety rule: the only mode we ever switch automatically is Running (802) -> Regular (501).
Any other state (damping, zero torque, fallen, unknown) raises ModeError and sends nothing.
"""
from __future__ import annotations

import time
from typing import Callable, Protocol

from g1kit import settings


class ModeError(RuntimeError):
    """The robot is not in a mode we are allowed to start teleop from."""


class LocoClientLike(Protocol):
    """The two LocoClient calls we use (kept as a Protocol so tests can fake the robot)."""

    def GetFsmId(self) -> tuple[int, int]: ...
    def SetFsmId(self, fsm_id: int) -> int: ...


def connect(interface: str = settings.NETWORK_INTERFACE) -> LocoClientLike:
    """Create a LocoClient on the robot network (imports the Unitree SDK lazily)."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

    ChannelFactoryInitialize(0, interface)
    client = LocoClient()
    client.SetTimeout(2.0)
    client.Init()
    return client


def read_fsm(client: LocoClientLike) -> int:
    """Return the robot's current FSM id, or raise ModeError if it cannot be read."""
    code, fsm = client.GetFsmId()
    if code != 0:
        raise ModeError(f"Cannot read robot mode (GetFsmId returned {code})")
    return fsm


def ensure_regular_mode(
    client: LocoClientLike,
    *,
    allow_switch: bool,
    wait_s: float = 8.0,
    sleep: Callable[[float], None] = time.sleep,
    clock: Callable[[], float] = time.monotonic,
) -> int:
    """Return 501 once the robot is in Regular mode.

    Already 501            -> nothing is sent.
    802 and allow_switch   -> SetFsmId(501), then wait until the robot reports 501.
    anything else          -> ModeError (nothing is sent).
    """
    regular = settings.REGULAR_FSM
    fsm = read_fsm(client)
    if fsm == regular:
        return fsm
    if fsm not in settings.AUTO_SWITCH_FROM:
        raise ModeError(
            f"Robot is in FSM {fsm}, not {regular} (Regular). Only {sorted(settings.AUTO_SWITCH_FROM)} "
            f"is switched automatically. Stand the robot up in Regular mode with the remote, then retry."
        )
    if not allow_switch:
        raise ModeError(f"Robot is in FSM {fsm}; re-run with --fix to switch it to {regular}.")

    code = client.SetFsmId(regular)
    if code != 0:
        raise ModeError(f"SetFsmId({regular}) returned {code}")
    deadline = clock() + wait_s
    while clock() < deadline:
        code, current = client.GetFsmId()
        if code == 0 and current == regular:
            return current
        sleep(0.3)
    raise ModeError(f"Robot did not reach FSM {regular} within {wait_s:.0f} s")
