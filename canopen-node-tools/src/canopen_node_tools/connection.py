"""Opening a CANopen network and a remote node with python-canopen."""
from __future__ import annotations

import os
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, Optional

import canopen

PACKAGED_EDS = Path(__file__).resolve().parent / "data" / "robocar_drive.eds"


def default_eds() -> str:
    return os.environ.get("CANOPEN_EDS", str(PACKAGED_EDS))


@dataclass
class BusConfig:
    channel: str = "can0"
    interface: str = "socketcan"
    bitrate: int = 500000
    node_id: int = 0x10
    eds: Optional[str] = None
    sdo_timeout: float = 1.0


def connect_network(cfg: BusConfig) -> canopen.Network:
    network = canopen.Network()
    kwargs = {"channel": cfg.channel, "bitrate": cfg.bitrate}
    if cfg.interface == "virtual":
        # python-can's virtual bus is process-local; it is what the tests use.
        kwargs["receive_own_messages"] = False
    try:
        network.connect(interface=cfg.interface, **kwargs)
    except TypeError:                       # python-can < 4 spells it bustype
        network.connect(bustype=cfg.interface, **kwargs)
    return network


@contextmanager
def open_node(cfg: BusConfig) -> Iterator[canopen.RemoteNode]:
    """Yield a RemoteNode with the EDS loaded; disconnect on the way out."""
    network = connect_network(cfg)
    try:
        node = network.add_node(cfg.node_id, cfg.eds or default_eds())
        node.sdo.RESPONSE_TIMEOUT = cfg.sdo_timeout
        yield node
    finally:
        try:
            network.disconnect()
        except Exception:
            pass
