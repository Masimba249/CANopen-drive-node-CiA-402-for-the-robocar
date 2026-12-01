"""
Firmware update over CANopen, with rollback.

The protocol (firmware/components/fota/fota.c on the node):

    2100h:01 = size            how many bytes are coming
    2100h:02 = CRC-32          zlib CRC of the whole image
    2100h:03 = 1 (BEGIN)       node erases the spare OTA slot
    2101h    = <image>         SDO block download
    2100h:03 = 2 (ACTIVATE)    node checks size + CRC, switches slot, reboots
    ... node boots the new image on probation (status 3, pending confirm) ...
    2100h:03 = 4 (CONFIRM)     marks the new image good

If CONFIRM never arrives the node reverts to the previous image after
2100h:08 seconds. This client only confirms once the new image has booted,
answered on the bus, and identified itself as the same device.
"""
from __future__ import annotations

import struct
import threading
import time
import zlib
from dataclasses import dataclass
from typing import Callable, Optional

import canopen

from . import cia402

CTRL, IMAGE = 0x2100, 0x2101
SUB_SIZE, SUB_CRC, SUB_CMD, SUB_STATUS, SUB_RECEIVED = 1, 2, 3, 4, 5
SUB_SLOT, SUB_VERSION, SUB_CONFIRM_TIMEOUT = 6, 7, 8

CMD_BEGIN, CMD_ACTIVATE, CMD_ABORT, CMD_CONFIRM = 1, 2, 3, 4

ST_IDLE, ST_RECEIVING, ST_ACTIVATED, ST_PENDING = 0x00, 0x01, 0x02, 0x03
STATUS = {
    0x00: "idle",
    0x01: "receiving",
    0x02: "activated, rebooting",
    0x03: "pending confirm",
    0x81: "error: wrong state or drive not safe",
    0x82: "error: size",
    0x83: "error: CRC",
    0x84: "error: flash",
}

ESP_IMAGE_MAGIC = 0xE9
ESP_APP_DESC_MAGIC = 0xABCD5432
ESP_APP_DESC_OFFSET = 0x20          # 24-byte image header + 8-byte segment header

Log = Callable[[str], None]
Progress = Callable[[int, int], None]


class OtaError(Exception):
    pass


def status_text(code: int) -> str:
    return STATUS.get(code, f"0x{code:02X}")


# --- the image -------------------------------------------------------------

@dataclass
class ImageInfo:
    size: int
    crc32: int
    project: Optional[str] = None
    version: Optional[str] = None
    idf_version: Optional[str] = None


def _cstr(raw: bytes) -> str:
    return raw.split(b"\0", 1)[0].decode("ascii", errors="replace")


def inspect_image(data: bytes, check_format: bool = True) -> ImageInfo:
    """
    Size, CRC and, for an ESP-IDF application image, the project name and
    version from its esp_app_desc_t. Raises OtaError if ``check_format`` and
    it does not look like an ESP-IDF application image.
    """
    info = ImageInfo(size=len(data), crc32=zlib.crc32(data) & 0xFFFFFFFF)
    if len(data) < 256:
        if check_format:
            raise OtaError(f"{len(data)} bytes is too small to be a firmware image")
        return info
    if data[0] != ESP_IMAGE_MAGIC:
        if check_format:
            raise OtaError("not an ESP-IDF application image (first byte is "
                           f"0x{data[0]:02X}, expected 0xE9); --force to send it anyway")
        return info
    off = ESP_APP_DESC_OFFSET
    (magic,) = struct.unpack_from("<I", data, off)
    if magic == ESP_APP_DESC_MAGIC:
        info.version = _cstr(data[off + 0x10:off + 0x30])
        info.project = _cstr(data[off + 0x30:off + 0x50])
        info.idf_version = _cstr(data[off + 0x70:off + 0x90])
    return info


# --- talking to the node ---------------------------------------------------

def read_status(node) -> dict:
    sdo = node.sdo[CTRL]
    return {
        "status": sdo[SUB_STATUS].raw,
        "status_text": status_text(sdo[SUB_STATUS].raw),
        "bytes_received": sdo[SUB_RECEIVED].raw,
        "image_size": sdo[SUB_SIZE].raw,
        "running_slot": sdo[SUB_SLOT].raw,
        "running_version": sdo[SUB_VERSION].raw,
        "confirm_timeout_s": sdo[SUB_CONFIRM_TIMEOUT].raw,
    }


def _identity(node) -> tuple:
    return tuple(node.sdo[0x1018][i].raw for i in (1, 2))


def _command(node, cmd: int):
    node.sdo[CTRL][SUB_CMD].raw = cmd


def powered_axes(node) -> list[int]:
    """1-based axes whose power stage may be live."""
    live = []
    for axis in range(1, 9):
        index = cia402.axis_index(cia402.STATUSWORD, axis)
        if index not in node.object_dictionary:
            break
        state = cia402.decode_state(node.sdo[index].raw)
        if state in (cia402.SWITCHED_ON, cia402.OPERATION_ENABLED,
                     cia402.QUICK_STOP_ACTIVE, cia402.FAULT_REACTION_ACTIVE):
            live.append(axis)
    return live


def abort(node):
    _command(node, CMD_ABORT)


def confirm(node, expect_identity: Optional[tuple] = None):
    """Mark the running image good. Refuses unless it is on probation."""
    status = node.sdo[CTRL][SUB_STATUS].raw
    if status != ST_PENDING:
        raise OtaError(f"node is not awaiting confirmation (status: {status_text(status)})")
    if expect_identity is not None and _identity(node) != expect_identity:
        raise OtaError("the rebooted node reports a different vendor/product code; "
                       "not confirming, it will roll back")
    _command(node, CMD_CONFIRM)


class _BootWatch:
    """Sets an event when the node sends its NMT boot-up message."""

    def __init__(self, node):
        self.node = node
        self.cob_id = 0x700 + node.id
        self.event = threading.Event()

    def __enter__(self):
        self.node.network.subscribe(self.cob_id, self._on_msg)
        return self

    def __exit__(self, *exc):
        try:
            self.node.network.unsubscribe(self.cob_id, self._on_msg)
        except Exception:
            pass

    def _on_msg(self, can_id, data, timestamp):
        if len(data) >= 1 and data[0] == 0x00:
            self.event.set()


def _wait_sdo(node, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            node.sdo[CTRL][SUB_STATUS].raw
            return True
        except (canopen.SdoCommunicationError, canopen.SdoAbortedError):
            time.sleep(0.25)
    return False


def _download(node, data: bytes, block: bool, progress: Optional[Progress], log: Log):
    var = node.sdo[IMAGE]
    try:
        stream = var.open("wb", size=len(data), block_transfer=block)
    except Exception as exc:
        if not block:
            raise
        log(f"block transfer unavailable ({exc}); using segmented transfer")
        stream = var.open("wb", size=len(data), block_transfer=False)
    sent = 0
    with stream as f:
        for off in range(0, len(data), 4096):
            part = data[off:off + 4096]
            f.write(part)
            sent += len(part)
            if progress:
                progress(sent, len(data))


@dataclass
class FlashResult:
    before_version: str
    before_slot: str
    after_version: Optional[str] = None
    after_slot: Optional[str] = None
    confirmed: bool = False


def flash(node, data: bytes, *, block: bool = True, confirm_image: bool = True,
          wait: bool = True, erase_timeout: float = 15.0, reboot_timeout: float = 30.0,
          progress: Optional[Progress] = None, log: Log = lambda s: None) -> FlashResult:
    """
    Run the whole update. With ``wait=False`` return right after ACTIVATE
    (confirm later with ``confirm()``); with ``confirm_image=False`` wait
    for the reboot but leave the image on probation, so it rolls back.
    """
    status = node.sdo[CTRL][SUB_STATUS].raw
    if status == ST_PENDING:
        raise OtaError("the running image is still on probation; confirm it or let "
                       "it roll back before starting another update")
    live = powered_axes(node)
    if live:
        raise OtaError(f"axis {', '.join(map(str, live))} has its power stage on; "
                       "the node refuses updates while a motor can move "
                       "(--disable-axes to switch them off first)")

    result = FlashResult(before_version=node.sdo[CTRL][SUB_VERSION].raw,
                         before_slot=node.sdo[CTRL][SUB_SLOT].raw)
    identity = _identity(node)
    crc = zlib.crc32(data) & 0xFFFFFFFF

    sdo_timeout = node.sdo.RESPONSE_TIMEOUT
    activated = False
    try:
        node.sdo[CTRL][SUB_SIZE].raw = len(data)
        node.sdo[CTRL][SUB_CRC].raw = crc
        log("erasing the spare slot")
        node.sdo.RESPONSE_TIMEOUT = max(sdo_timeout, erase_timeout)
        _command(node, CMD_BEGIN)                 # answered when the erase is done
        node.sdo.RESPONSE_TIMEOUT = sdo_timeout
        status = node.sdo[CTRL][SUB_STATUS].raw
        if status != ST_RECEIVING:
            raise OtaError(f"node refused BEGIN: {status_text(status)}")

        log(f"sending {len(data)} bytes")
        _download(node, data, block, progress, log)
        got = node.sdo[CTRL][SUB_RECEIVED].raw
        if got != len(data):
            raise OtaError(f"node received {got} of {len(data)} bytes")

        with _BootWatch(node) as boot:
            log("verifying and activating")
            try:
                _command(node, CMD_ACTIVATE)
            except canopen.SdoAbortedError as exc:
                status = node.sdo[CTRL][SUB_STATUS].raw
                raise OtaError(f"activation refused ({status_text(status)}): {exc}") from exc
            activated = True
            if not wait:
                return result
            log("waiting for the node to reboot")
            if not boot.event.wait(reboot_timeout):
                raise OtaError("no boot-up message from the node; if it did reboot it "
                               "will roll back on its own")
    except BaseException:
        node.sdo.RESPONSE_TIMEOUT = sdo_timeout
        if not activated:           # after ACTIVATE the old session is gone
            try:
                abort(node)
            except Exception:
                pass
        raise

    if not _wait_sdo(node, reboot_timeout):
        raise OtaError("node sent boot-up but does not answer SDO; it will roll back")

    st = read_status(node)
    result.after_version = st["running_version"]
    result.after_slot = st["running_slot"]
    if st["status"] != ST_PENDING:
        raise OtaError(f"node came back in {result.after_slot} with status "
                       f"'{st['status_text']}', not pending confirm: the new image "
                       "was not booted")
    if not confirm_image:
        return result
    confirm(node, expect_identity=identity)
    result.confirmed = True
    return result
