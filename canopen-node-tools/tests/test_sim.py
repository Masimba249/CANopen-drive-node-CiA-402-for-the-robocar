"""
End to end: the canopen-node CLI against the real firmware CANopen stack.

Needs the simulator library from the robocar repository:

    make -C host_tests sim
    CANOPEN_SIM_LIB=host_tests/build/libcanopen_sim.so pytest canopen-node-tools/tests

Skipped otherwise (for example in the Debian package build).
"""
import json
import os
import struct
import sys
from pathlib import Path

import pytest

from canopen_node_tools import cli, ota

LIB = os.environ.get("CANOPEN_SIM_LIB")
pytestmark = pytest.mark.skipif(not LIB or not Path(LIB).exists(),
                                reason="CANOPEN_SIM_LIB not set (see module docstring)")


@pytest.fixture
def sim(monkeypatch):
    tools = Path(__file__).resolve().parents[2] / "master" / "tools"
    sys.path.insert(0, str(tools))
    import sim_node
    monkeypatch.setattr(sim_node, "LIB", Path(LIB))
    node = sim_node.SimulatedNode(node_id=0x10, channel="cnt-sim").start()
    monkeypatch.setenv("CANOPEN_INTERFACE", "virtual")
    monkeypatch.setenv("CANOPEN_CHANNEL", "cnt-sim")
    yield node
    node.stop()


def run(capsys, *argv):
    code = cli.main(list(argv))
    out = capsys.readouterr()
    return code, out.out, out.err


def test_info(sim, capsys):
    code, out, _ = run(capsys, "--json", "info")
    assert code == 0
    info = json.loads(out)
    assert info["device_type"] == 0x00020192
    assert info["firmware_version"] == "1.0.0-sim"
    assert [a["state"] for a in info["axes"]] == ["SWITCH ON DISABLED"] * 2


def test_get_set_and_config_round_trip(sim, capsys, tmp_path):
    assert run(capsys, "set", "0x6083=8000", "Producer heartbeat time=250")[0] == 0
    code, out, _ = run(capsys, "get", "-r", "6083", "1017")
    assert code == 0 and out.split() == ["8000", "250"]

    code, out, _ = run(capsys, "dump", "--config")
    assert code == 0 and "0x6083:00=8000" in out
    cfg = tmp_path / "node.cfg"
    cfg.write_text(out)
    assert run(capsys, "set", "6083=1")[0] == 0
    assert run(capsys, "set", "--file", str(cfg), "--save")[0] == 0
    assert run(capsys, "get", "-r", "6083")[1].strip() == "8000"


def test_set_rejects_bad_values_before_writing_anything(sim, capsys):
    run(capsys, "set", "6083=1234")
    code, _, err = run(capsys, "set", "6083=5", "1017=-1")
    assert code == cli.EXIT_USAGE and "out of range" in err
    assert run(capsys, "get", "-r", "6083")[1].strip() == "1234"


def test_sdo_abort_maps_to_exit_4(sim, capsys):
    code, _, err = run(capsys, "set", "--type", "u32", "5FFF:1=1")
    assert code == cli.EXIT_ABORT and "refused" in err


def test_state_machine(sim, capsys):
    code, out, _ = run(capsys, "state", "enabled")
    assert code == 0 and out.count("OPERATION ENABLED") == 2
    assert sim.powered(0) and sim.powered(1)

    code, out, _ = run(capsys, "state", "quick-stop", "-a", "1")
    assert code == 0 and "axis 1" in out and "axis 2" not in out

    sim.inject_fault(1)
    code, out, _ = run(capsys, "state", "enabled", "-a", "2")
    assert code == cli.EXIT_FAILED and "FAULT" in out
    code, out, _ = run(capsys, "state", "enabled", "-a", "2", "--clear-fault")
    assert code == 0 and "OPERATION ENABLED" in out

    assert run(capsys, "state", "disabled")[0] == 0
    assert not sim.powered(0) and not sim.powered(1)


def test_ota_refuses_while_enabled_then_flashes(sim, capsys, tmp_path):
    img = bytearray((i * 31 + (i >> 5)) & 0xFF for i in range(48 * 1024))
    img[0] = 0xE9
    struct.pack_into("<I", img, ota.ESP_APP_DESC_OFFSET, 0)
    path = tmp_path / "fw.bin"
    path.write_bytes(bytes(img))

    run(capsys, "state", "enabled")
    code, _, err = run(capsys, "ota", "flash", str(path), "--no-wait")
    assert code == cli.EXIT_FAILED and "power stage" in err

    # The simulator does not reboot, so stop after ACTIVATE.
    code, out, err = run(capsys, "ota", "flash", str(path), "--no-wait", "--disable-axes")
    assert code == 0, err
    assert sim.image_len() == len(img)
    assert sim.fota_status() == ota.ST_ACTIVATED
