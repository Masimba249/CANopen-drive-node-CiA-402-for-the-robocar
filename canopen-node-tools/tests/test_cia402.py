import pytest

from canopen_node_tools import cia402 as c


@pytest.mark.parametrize("sw,state", [
    (0x0000, c.NOT_READY),
    (0x0250, c.SWITCH_ON_DISABLED),
    (0x0231, c.READY_TO_SWITCH_ON),
    (0x0233, c.SWITCHED_ON),
    (0x0237, c.OPERATION_ENABLED),
    (0x0217, c.QUICK_STOP_ACTIVE),
    (0x021F, c.FAULT_REACTION_ACTIVE),
    (0x0218, c.FAULT),
])
def test_decode_state(sw, state):
    assert c.decode_state(sw) == state


def test_axis_index():
    assert c.axis_index(0x6041, 1) == 0x6041
    assert c.axis_index(0x6041, 2) == 0x6841
    with pytest.raises(ValueError):
        c.axis_index(0x6041, 0)


@pytest.mark.parametrize("current,target,cw", [
    (c.SWITCH_ON_DISABLED, c.OPERATION_ENABLED, c.CW_SHUTDOWN),
    (c.READY_TO_SWITCH_ON, c.OPERATION_ENABLED, c.CW_SWITCH_ON),
    (c.SWITCHED_ON, c.OPERATION_ENABLED, c.CW_ENABLE_OPERATION),
    (c.OPERATION_ENABLED, c.SWITCHED_ON, c.CW_SWITCH_ON),
    (c.OPERATION_ENABLED, c.READY_TO_SWITCH_ON, c.CW_SHUTDOWN),
    (c.OPERATION_ENABLED, c.SWITCH_ON_DISABLED, c.CW_DISABLE_VOLTAGE),
    (c.QUICK_STOP_ACTIVE, c.OPERATION_ENABLED, c.CW_DISABLE_VOLTAGE),
    (c.SWITCH_ON_DISABLED, c.SWITCHED_ON, c.CW_SHUTDOWN),
])
def test_next_command(current, target, cw):
    assert c.next_command(current, target) == cw


def test_next_command_terminal_and_transient():
    assert c.next_command(c.SWITCHED_ON, c.SWITCHED_ON) is None
    assert c.next_command(c.NOT_READY, c.OPERATION_ENABLED) is c.WAIT
    with pytest.raises(c.FaultError):
        c.next_command(c.FAULT, c.OPERATION_ENABLED)


class FakeAxis:
    """Just enough of the firmware's state machine to exercise the loop."""

    SW = {c.SWITCH_ON_DISABLED: 0x0250, c.READY_TO_SWITCH_ON: 0x0231,
          c.SWITCHED_ON: 0x0233, c.OPERATION_ENABLED: 0x0237,
          c.QUICK_STOP_ACTIVE: 0x0217, c.FAULT: 0x0218}

    def __init__(self, state=c.SWITCH_ON_DISABLED):
        self.state = state
        self.prev_cw = 0
        self.writes = []

    def read(self, index):
        assert index == 0x6041
        return self.SW[self.state]

    def write(self, index, cw):
        assert index == 0x6040
        self.writes.append(cw)
        s = self.state
        if s == c.FAULT:
            if cw & 0x80 and not self.prev_cw & 0x80:
                self.state = c.SWITCH_ON_DISABLED
        elif cw == c.CW_DISABLE_VOLTAGE:
            self.state = c.SWITCH_ON_DISABLED
        elif cw == c.CW_QUICK_STOP:
            self.state = c.QUICK_STOP_ACTIVE if s == c.OPERATION_ENABLED else c.SWITCH_ON_DISABLED
        elif cw == c.CW_SHUTDOWN and s != c.QUICK_STOP_ACTIVE:
            self.state = c.READY_TO_SWITCH_ON
        elif cw == c.CW_SWITCH_ON and s in (c.READY_TO_SWITCH_ON, c.OPERATION_ENABLED):
            self.state = c.SWITCHED_ON
        elif cw == c.CW_ENABLE_OPERATION and s == c.SWITCHED_ON:
            self.state = c.OPERATION_ENABLED
        self.prev_cw = cw


def test_drive_to_enabled_and_back():
    ax = FakeAxis()
    assert c.drive_to(ax.read, ax.write, 1, c.OPERATION_ENABLED, poll=0) == c.OPERATION_ENABLED
    assert ax.writes == [c.CW_SHUTDOWN, c.CW_SWITCH_ON, c.CW_ENABLE_OPERATION]
    assert c.drive_to(ax.read, ax.write, 1, c.SWITCH_ON_DISABLED, poll=0) == c.SWITCH_ON_DISABLED


def test_drive_to_refuses_fault():
    ax = FakeAxis(c.FAULT)
    with pytest.raises(c.FaultError):
        c.drive_to(ax.read, ax.write, 1, c.OPERATION_ENABLED, poll=0)
    assert ax.writes == []


def test_fault_reset_uses_a_rising_edge():
    ax = FakeAxis(c.FAULT)
    ax.prev_cw = 0x80                      # bit 7 parked high by a previous master
    assert c.fault_reset(ax.read, ax.write, 1, poll=0) == c.SWITCH_ON_DISABLED
    assert ax.writes[:2] == [c.CW_DISABLE_VOLTAGE, c.CW_FAULT_RESET]


def test_quick_stop():
    ax = FakeAxis(c.OPERATION_ENABLED)
    assert c.quick_stop(ax.read, ax.write, 1, poll=0) == c.QUICK_STOP_ACTIVE


def test_drive_to_times_out():
    class Stuck(FakeAxis):
        def write(self, index, cw):
            self.writes.append(cw)

    ax = Stuck()
    with pytest.raises(c.Cia402Error, match="timed out"):
        c.drive_to(ax.read, ax.write, 1, c.OPERATION_ENABLED, timeout=0.05, poll=0.01)
