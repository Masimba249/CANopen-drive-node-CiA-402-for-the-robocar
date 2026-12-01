"""
CiA 402 power state machine, as seen from the master.

Nothing in here touches the bus: the planner takes the current state and a
target and returns the next controlword to send, so it can be tested on its
own and reused with any transport. ``drive_to()`` wraps it in the
read-statusword / write-controlword loop.
"""
from __future__ import annotations

import time
from typing import Callable, Optional

AXIS_OFFSET = 0x800          # CiA 402 multi-axis index offset
CONTROLWORD = 0x6040
STATUSWORD = 0x6041

# Controlword commands (CiA 402, table "device control commands").
CW_DISABLE_VOLTAGE = 0x0000
CW_QUICK_STOP = 0x0002
CW_SHUTDOWN = 0x0006
CW_SWITCH_ON = 0x0007          # also "disable operation" from OPERATION ENABLED
CW_ENABLE_OPERATION = 0x000F
CW_FAULT_RESET = 0x0080

NOT_READY = "NOT READY TO SWITCH ON"
SWITCH_ON_DISABLED = "SWITCH ON DISABLED"
READY_TO_SWITCH_ON = "READY TO SWITCH ON"
SWITCHED_ON = "SWITCHED ON"
OPERATION_ENABLED = "OPERATION ENABLED"
QUICK_STOP_ACTIVE = "QUICK STOP ACTIVE"
FAULT_REACTION_ACTIVE = "FAULT REACTION ACTIVE"
FAULT = "FAULT"

# Order matters: the masks overlap, the more specific ones come first.
_STATE_MASKS = (
    (0x004F, 0x0000, NOT_READY),
    (0x004F, 0x0040, SWITCH_ON_DISABLED),
    (0x006F, 0x0021, READY_TO_SWITCH_ON),
    (0x006F, 0x0023, SWITCHED_ON),
    (0x006F, 0x0027, OPERATION_ENABLED),
    (0x006F, 0x0007, QUICK_STOP_ACTIVE),
    (0x004F, 0x000F, FAULT_REACTION_ACTIVE),
    (0x004F, 0x0008, FAULT),
)

# Names accepted on the command line -> state.
TARGETS = {
    "disabled": SWITCH_ON_DISABLED,
    "switch-on-disabled": SWITCH_ON_DISABLED,
    "ready": READY_TO_SWITCH_ON,
    "ready-to-switch-on": READY_TO_SWITCH_ON,
    "switched-on": SWITCHED_ON,
    "enabled": OPERATION_ENABLED,
    "operation-enabled": OPERATION_ENABLED,
}

WAIT = object()   # planner result: the drive is in a transient state


class Cia402Error(Exception):
    """A transition could not be made."""


class FaultError(Cia402Error):
    """The axis is in FAULT and the caller did not ask for a fault reset."""


def decode_state(statusword: int) -> str:
    for mask, value, name in _STATE_MASKS:
        if statusword & mask == value:
            return name
    return f"UNKNOWN (0x{statusword:04X})"


def statusword_flags(statusword: int) -> list[str]:
    """The bits worth showing a human, beyond the state itself."""
    names = {
        4: "voltage enabled",
        7: "warning",
        9: "remote",
        10: "target reached",
        11: "internal limit active",
    }
    return [n for bit, n in names.items() if statusword & (1 << bit)]


def axis_index(base: int, axis: int) -> int:
    """Object index for 1-based ``axis`` (axis 1 is at the base index)."""
    if axis < 1 or axis > 8:
        raise ValueError(f"axis must be 1..8, not {axis}")
    return base + AXIS_OFFSET * (axis - 1)


def next_command(current: str, target: str):
    """
    One step from ``current`` towards ``target``.

    Returns ``None`` when already there, ``WAIT`` for a transient state, or
    the controlword to write. Uses only the single-step transitions every
    CiA 402 drive must accept, so it is not specific to this node.
    """
    if current == target:
        return None
    if current in (NOT_READY, FAULT_REACTION_ACTIVE):
        return WAIT
    if current == FAULT:
        raise FaultError("axis is in FAULT; reset the fault first")
    if current == QUICK_STOP_ACTIVE:
        # T16 back to OPERATION ENABLED only exists for some option codes;
        # going through SWITCH ON DISABLED works for all of them.
        return CW_DISABLE_VOLTAGE

    if target == SWITCH_ON_DISABLED:
        return CW_DISABLE_VOLTAGE                                # T7/T9/T10/T12

    if target == READY_TO_SWITCH_ON:
        return CW_SHUTDOWN                                       # T2/T6/T8

    if target == SWITCHED_ON:
        if current == SWITCH_ON_DISABLED:
            return CW_SHUTDOWN                                   # T2
        return CW_SWITCH_ON                                      # T3/T5

    if target == OPERATION_ENABLED:
        if current == SWITCH_ON_DISABLED:
            return CW_SHUTDOWN                                   # T2
        if current == READY_TO_SWITCH_ON:
            return CW_SWITCH_ON                                  # T3
        return CW_ENABLE_OPERATION                               # T4

    raise Cia402Error(f"{target} is not a state that can be commanded")


ReadFn = Callable[[int], int]
WriteFn = Callable[[int, int], None]


def drive_to(read: ReadFn, write: WriteFn, axis: int, target: str,
             timeout: float = 2.0, poll: float = 0.02,
             on_step: Optional[Callable[[str, int], None]] = None) -> str:
    """
    Walk ``axis`` to ``target``, confirming every step from the statusword.

    ``read(index)`` returns an integer object value, ``write(index, value)``
    writes one. Returns the final state; raises Cia402Error on timeout.
    """
    sw_index = axis_index(STATUSWORD, axis)
    cw_index = axis_index(CONTROLWORD, axis)
    deadline = time.monotonic() + timeout
    last_cmd = None
    while True:
        state = decode_state(read(sw_index))
        cmd = next_command(state, target)
        if cmd is None:
            return state
        if time.monotonic() > deadline:
            raise Cia402Error(f"timed out in {state} on the way to {target}")
        if cmd is not WAIT:
            if on_step and cmd != last_cmd:
                on_step(state, cmd)
            write(cw_index, cmd)
            last_cmd = cmd
        time.sleep(poll)


def fault_reset(read: ReadFn, write: WriteFn, axis: int,
                timeout: float = 1.0, poll: float = 0.02) -> str:
    """
    Clear a latched fault. The reset acts on the 0 -> 1 edge of bit 7, so
    the bit is cleared first. Returns the resulting state; raises if the
    axis is still in FAULT (the cause is still present).
    """
    sw_index = axis_index(STATUSWORD, axis)
    cw_index = axis_index(CONTROLWORD, axis)
    if decode_state(read(sw_index)) not in (FAULT, FAULT_REACTION_ACTIVE):
        return decode_state(read(sw_index))
    write(cw_index, CW_DISABLE_VOLTAGE)
    time.sleep(poll)
    write(cw_index, CW_FAULT_RESET)
    deadline = time.monotonic() + timeout
    while True:
        state = decode_state(read(sw_index))
        if state not in (FAULT, FAULT_REACTION_ACTIVE):
            write(cw_index, CW_DISABLE_VOLTAGE)
            return state
        if time.monotonic() > deadline:
            write(cw_index, CW_DISABLE_VOLTAGE)
            raise Cia402Error("fault did not clear; its cause is probably still present")
        time.sleep(poll)


def quick_stop(read: ReadFn, write: WriteFn, axis: int,
               timeout: float = 2.0, poll: float = 0.02) -> str:
    """
    Send QUICK STOP whatever the state (it is the emergency command) and wait
    for the drive to come to rest in QUICK STOP ACTIVE or SWITCH ON DISABLED,
    depending on its quick-stop option code (605Ah).
    """
    sw_index = axis_index(STATUSWORD, axis)
    write(axis_index(CONTROLWORD, axis), CW_QUICK_STOP)
    deadline = time.monotonic() + timeout
    while True:
        state = decode_state(read(sw_index))
        if state in (QUICK_STOP_ACTIVE, SWITCH_ON_DISABLED, FAULT):
            return state
        if time.monotonic() > deadline:
            raise Cia402Error(f"still {state} after quick stop")
        time.sleep(poll)
