from pathlib import Path

import pytest

from canopen_node_tools import __version__, cli
from canopen_node_tools.connection import PACKAGED_EDS


def test_version(capsys):
    with pytest.raises(SystemExit) as exc:
        cli.main(["--version"])
    assert exc.value.code == 0
    assert __version__ in capsys.readouterr().out


def test_bus_options_before_or_after_the_command(monkeypatch):
    monkeypatch.delenv("CANOPEN_NODE", raising=False)
    a = cli.parse_args(["-n", "0x20", "-c", "vcan0", "info"])
    assert (a.node, a.channel) == (0x20, "vcan0")
    a = cli.parse_args(["info", "-n", "0x21"])
    assert a.node == 0x21 and a.channel == "can0"
    a = cli.parse_args(["ota", "flash", "x.bin", "--node", "5"])
    assert a.node == 5 and a.func is cli.cmd_ota_flash


def test_environment_defaults(monkeypatch):
    monkeypatch.setenv("CANOPEN_NODE", "0x22")
    monkeypatch.setenv("CANOPEN_CHANNEL", "can1")
    a = cli.parse_args(["info"])
    assert (a.node, a.channel) == (0x22, "can1")
    assert cli.parse_args(["info", "-n", "3"]).node == 3     # flag beats env


def test_bad_environment_is_a_usage_error(monkeypatch, capsys):
    monkeypatch.setenv("CANOPEN_NODE", "banana")
    assert cli.main(["info"]) == cli.EXIT_USAGE
    assert "CANOPEN_NODE" in capsys.readouterr().err


def test_node_id_range():
    with pytest.raises(SystemExit):
        cli.parse_args(["info", "-n", "0"])
    with pytest.raises(SystemExit):
        cli.parse_args(["info", "-n", "128"])


def test_set_needs_something(capsys):
    assert cli.main(["set", "-i", "virtual", "-c", "test-empty"]) == cli.EXIT_USAGE


def test_missing_interface_is_a_bus_error(capsys):
    # A socketcan interface that cannot exist; on non-Linux hosts python-can
    # fails differently but must still map to the bus exit code.
    code = cli.main(["info", "-c", "nosuchcan9", "-t", "0.1"])
    assert code == cli.EXIT_BUS
    assert "nosuchcan9" in capsys.readouterr().err


def test_no_answer_is_a_bus_error(capsys):
    code = cli.main(["info", "-i", "virtual", "-c", "nobody-here", "-t", "0.1"])
    assert code == cli.EXIT_BUS
    assert "no answer" in capsys.readouterr().err


def test_packaged_eds_matches_the_repository_copy():
    repo_copy = Path(__file__).resolve().parents[2] / "master" / "eds" / "robocar_drive.eds"
    if not repo_copy.exists():
        pytest.skip("not inside the robocar repository")
    assert PACKAGED_EDS.read_bytes() == repo_copy.read_bytes(), \
        "the packaged EDS has drifted from master/eds; copy it again"
