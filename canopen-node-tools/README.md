# canopen-node-tools

`canopen-node`: a command-line tool for the robocar CANopen drive node (and
any other CiA 301 / CiA 402 node), built on python-canopen and SocketCAN,
packaged for Debian.

```console
$ sudo systemctl enable --now canopen-node-tools@can0
$ canopen-node scan
0x10 ( 16)  device type 0x00020192 (CiA 402)  Robocar CiA402 Drive

$ canopen-node set 6083=8000 6883=8000 --save
$ canopen-node state enabled
axis 1: OPERATION ENABLED      (0x0237)
axis 2: OPERATION ENABLED      (0x0237)

$ canopen-node ota flash build/robocar_canopen_drive.bin
```

| Command | What it does |
|---|---|
| `scan` | list the nodes that answer |
| `info` | identity, versions, firmware slot, axis states, error history |
| `get OBJ...` | read objects, by index (`2002:1`) or EDS name |
| `set OBJ=VAL... [--save]` | write objects; all values are type- and range-checked first, then each is read back |
| `dump [--config]` | read everything; `--config` writes a backup that `set --file` replays |
| `save`, `restore-defaults` | 1010h / 1011h |
| `nmt start\|stop\|pre-operational\|reset\|reset-communication` | NMT commands |
| `state [TARGET] [-a N]` | show or change the CiA 402 state, one checked transition at a time |
| `ota flash IMAGE` | firmware update with automatic rollback |
| `ota status\|confirm\|abort` | inspect or finish an update by hand |

`--json` on any command gives machine-readable output; exit codes separate
"bus problem" (3) from "node refused" (4) from "bad arguments" (2). The full
reference is the man page, `man canopen-node`, source in
[man/canopen-node.1](man/canopen-node.1).

## The Debian package

| Piece | Where |
|---|---|
| Python package and `canopen-node` entry point, built with dh-python / pybuild | `pyproject.toml`, `src/` |
| `canopen-node-tools@.service`: configures and brings up a CAN interface | `debian/canopen-node-tools@.service` |
| udev rule: starts that unit when a USB-CAN adapter appears | `debian/canopen-node-tools.udev` |
| Interface settings (bit rate, txqueuelen, ...) | `etc/default/canopen-node-tools` |
| Man page | `man/canopen-node.1` |

Build and check it on Debian 13 (trixie) or later:

```bash
sudo apt build-dep ./
dpkg-buildpackage -us -uc -b
lintian --pedantic ../canopen-node-tools_*.deb
```

The unit is a template, so nothing is enabled at install time:
`systemctl enable canopen-node-tools@can0` makes `can0` come up whenever it
appears, at boot for an MCP2515 HAT or on hot-plug for a USB adapter.

## Tests

```bash
python3 -m pytest                       # unit tests, no hardware

# End to end against the real firmware CANopen stack, from the repo root:
make -C host_tests sim
CANOPEN_SIM_LIB=$PWD/host_tests/build/libcanopen_sim.so \
    python3 -m pytest canopen-node-tools/tests
```

The end-to-end tests run the `canopen-node` CLI against the firmware's own
object dictionary, SDO server (including block download), and CiA 402 state
machine, compiled for the host by `host_tests/`.

The EDS in `src/canopen_node_tools/data/` is a copy of
`master/eds/robocar_drive.eds`; a test fails if the two drift apart.
