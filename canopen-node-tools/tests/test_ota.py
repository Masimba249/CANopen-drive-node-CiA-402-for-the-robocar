import struct
import zlib

import pytest

from canopen_node_tools import ota


def esp_image(version="1.2.3", project="robocar_canopen_drive", size=4096):
    img = bytearray(size)
    img[0] = 0xE9
    img[1] = 3                                      # segment count
    off = ota.ESP_APP_DESC_OFFSET
    struct.pack_into("<I", img, off, ota.ESP_APP_DESC_MAGIC)
    img[off + 0x10:off + 0x10 + len(version)] = version.encode()
    img[off + 0x30:off + 0x30 + len(project)] = project.encode()
    img[off + 0x70:off + 0x75] = b"v5.3\0"
    return bytes(img)


def test_inspect_esp_image():
    img = esp_image()
    info = ota.inspect_image(img)
    assert info.size == 4096 and info.crc32 == zlib.crc32(img)
    assert (info.project, info.version, info.idf_version) == \
        ("robocar_canopen_drive", "1.2.3", "v5.3")


def test_inspect_rejects_non_esp_unless_forced():
    junk = bytes(4096)
    with pytest.raises(ota.OtaError, match="0xE9"):
        ota.inspect_image(junk)
    assert ota.inspect_image(junk, check_format=False).version is None
    with pytest.raises(ota.OtaError, match="too small"):
        ota.inspect_image(b"\xe9" * 10)


# --- a fake node, enough for the safety rules ------------------------------

class Var:
    def __init__(self, store, key):
        self.store, self.key = store, key

    @property
    def raw(self):
        return self.store.read(self.key)

    @raw.setter
    def raw(self, value):
        self.store.write(self.key, value)


class Entry:
    def __init__(self, store, index):
        self.store, self.index = store, index

    def __getitem__(self, sub):
        return Var(self.store, (self.index, sub))

    @property
    def raw(self):
        return self.store.read((self.index, 0))

    @raw.setter
    def raw(self, value):
        self.store.write((self.index, 0), value)


class FakeSdo:
    RESPONSE_TIMEOUT = 0.3

    def __init__(self, store):
        self.store = store

    def __getitem__(self, index):
        return Entry(self.store, index)


class FakeNode:
    def __init__(self, status=ota.ST_IDLE, statusword=0x0250):
        self.values = {
            (0x2100, 4): status, (0x2100, 6): "ota_0", (0x2100, 7): "1.0.0",
            (0x1018, 1): 0xFEED, (0x1018, 2): 0x52430001,
            (0x6041, 0): statusword, (0x6841, 0): 0x0250,
        }
        self.commands = []
        self.object_dictionary = {0x6041: None, 0x6841: None}
        self.sdo = FakeSdo(self)
        self.id = 0x10

    def read(self, key):
        return self.values.get(key, 0)

    def write(self, key, value):
        if key == (0x2100, 3):
            self.commands.append(value)
            if value == ota.CMD_CONFIRM:
                self.values[(0x2100, 4)] = ota.ST_IDLE
        self.values[key] = value


def test_flash_refuses_while_a_motor_is_powered():
    node = FakeNode(statusword=0x0237)              # axis 1 OPERATION ENABLED
    with pytest.raises(ota.OtaError, match="axis 1"):
        ota.flash(node, esp_image())
    assert node.commands == []                      # nothing was erased


def test_flash_refuses_while_previous_update_on_probation():
    node = FakeNode(status=ota.ST_PENDING)
    with pytest.raises(ota.OtaError, match="probation"):
        ota.flash(node, esp_image())
    assert node.commands == []


def test_confirm_only_when_pending_and_same_device():
    node = FakeNode(status=ota.ST_IDLE)
    with pytest.raises(ota.OtaError, match="not awaiting"):
        ota.confirm(node)

    node = FakeNode(status=ota.ST_PENDING)
    with pytest.raises(ota.OtaError, match="different vendor"):
        ota.confirm(node, expect_identity=(0xFEED, 0x99999999))
    assert ota.CMD_CONFIRM not in node.commands

    ota.confirm(node, expect_identity=(0xFEED, 0x52430001))
    assert node.commands == [ota.CMD_CONFIRM]


def test_powered_axes():
    assert ota.powered_axes(FakeNode(statusword=0x0233)) == [1]
    assert ota.powered_axes(FakeNode(statusword=0x0218)) == []      # FAULT: power off
