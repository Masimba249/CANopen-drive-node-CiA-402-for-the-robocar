"""
Object dictionary access: parsing object references and values, reading and
writing them over SDO, and dumping a node's configuration.

Object references accepted everywhere:

    6083            index, hexadecimal (0x prefix or h suffix optional)
    2002:1          index and sub-index, both hexadecimal
    0x1018:0x02
    "Producer heartbeat time"            the EDS parameter name
    "Identity object.Serial number"      record name . entry name
"""
from __future__ import annotations

import re
import struct
from dataclasses import dataclass
from typing import Iterable, Iterator, Optional

from canopen.objectdictionary import datatypes as dt

# Objects that are commands or volatile state, not configuration. They are
# left out of a configuration dump so that replaying one is safe.
NON_CONFIG_INDICES = {
    0x1003,            # error history
    0x1010, 0x1011,    # store / restore signatures
    0x2100, 0x2101,    # firmware update control and image
}
# PDO communication and mapping parameters: restoring them needs a specific
# write order (invalidate, map, re-validate), so a plain replay is unsafe.
PDO_RANGE = range(0x1400, 0x1C00)

_INT_RANGES = {
    dt.BOOLEAN: (0, 1),
    dt.INTEGER8: (-0x80, 0x7F),
    dt.INTEGER16: (-0x8000, 0x7FFF),
    dt.INTEGER32: (-0x80000000, 0x7FFFFFFF),
    dt.INTEGER64: (-0x8000000000000000, 0x7FFFFFFFFFFFFFFF),
    dt.UNSIGNED8: (0, 0xFF),
    dt.UNSIGNED16: (0, 0xFFFF),
    dt.UNSIGNED32: (0, 0xFFFFFFFF),
    dt.UNSIGNED64: (0, 0xFFFFFFFFFFFFFFFF),
}
_TYPE_NAMES = {
    dt.BOOLEAN: "BOOLEAN", dt.INTEGER8: "INTEGER8", dt.INTEGER16: "INTEGER16",
    dt.INTEGER32: "INTEGER32", dt.INTEGER64: "INTEGER64",
    dt.UNSIGNED8: "UNSIGNED8", dt.UNSIGNED16: "UNSIGNED16",
    dt.UNSIGNED32: "UNSIGNED32", dt.UNSIGNED64: "UNSIGNED64",
    dt.REAL32: "REAL32", dt.REAL64: "REAL64",
    dt.VISIBLE_STRING: "VISIBLE_STRING", dt.OCTET_STRING: "OCTET_STRING",
    dt.UNICODE_STRING: "UNICODE_STRING", dt.DOMAIN: "DOMAIN",
}

# Raw types for objects that are not in the EDS: --type NAME.
RAW_TYPES = {
    "u8": ("<B", dt.UNSIGNED8), "u16": ("<H", dt.UNSIGNED16),
    "u32": ("<I", dt.UNSIGNED32), "u64": ("<Q", dt.UNSIGNED64),
    "i8": ("<b", dt.INTEGER8), "i16": ("<h", dt.INTEGER16),
    "i32": ("<i", dt.INTEGER32), "i64": ("<q", dt.INTEGER64),
    "f32": ("<f", dt.REAL32), "f64": ("<d", dt.REAL64),
    "str": (None, dt.VISIBLE_STRING), "hex": (None, dt.OCTET_STRING),
}


class ObjectError(Exception):
    """Bad object reference or value (a usage error, not a bus error)."""


@dataclass
class ObjectRef:
    index: int
    subindex: Optional[int]          # None: whole object / not given
    var: object = None               # ODVariable if known to the EDS
    container: object = None         # ODRecord / ODArray if the ref names one

    def label(self) -> str:
        sub = 0 if self.subindex is None else self.subindex
        return f"0x{self.index:04X}:{sub:02X}"

    @property
    def name(self) -> str:
        if self.var is None:
            return ""
        parent = getattr(self.var, "parent", None)
        if parent is not None and parent is not self.var and \
                hasattr(parent, "subindices") and parent.name != self.var.name:
            return f"{parent.name}.{self.var.name}"
        return self.var.name


_NUMERIC_REF = re.compile(
    r"^(?:0x)?([0-9a-f]{1,4})h?(?::(?:0x)?([0-9a-f]{1,2})h?)?$", re.IGNORECASE)


def _is_variable(obj) -> bool:
    return hasattr(obj, "data_type") and not hasattr(obj, "subindices")


def parse_ref(text: str, od) -> ObjectRef:
    """Turn a reference string into an ObjectRef, resolving it in ``od``."""
    text = text.strip()
    m = _NUMERIC_REF.match(text)
    if m:
        index = int(m.group(1), 16)
        sub = int(m.group(2), 16) if m.group(2) is not None else None
        return resolve(index, sub, od)

    # By name: exact, case-insensitive; "Record.Entry" for a sub-entry.
    by_name = {}
    for obj in od.values():
        by_name.setdefault(obj.name.lower(), obj)
    obj = by_name.get(text.lower())
    if obj is None and "." in text:
        head, _, tail = text.rpartition(".")
        parent = by_name.get(head.lower())
        if parent is not None and hasattr(parent, "subindices"):
            for sub in parent.values():
                if sub.name.lower() == tail.lower():
                    return ObjectRef(parent.index, sub.subindex, var=sub)
    if obj is None:
        raise ObjectError(f"no object called {text!r} in the EDS")
    if _is_variable(obj):
        return ObjectRef(obj.index, None, var=obj)
    return ObjectRef(obj.index, None, container=obj)


def resolve(index: int, sub: Optional[int], od) -> ObjectRef:
    obj = od.get(index) if hasattr(od, "get") else None
    if obj is None:
        try:
            obj = od[index]
        except KeyError:
            obj = None
    if obj is None:
        return ObjectRef(index, sub)                       # unknown: raw access
    if _is_variable(obj):
        if sub not in (None, 0):
            raise ObjectError(f"0x{index:04X} is a plain variable; it has no sub-index {sub}")
        return ObjectRef(index, None, var=obj)
    if sub is None:
        return ObjectRef(index, None, container=obj)
    try:
        return ObjectRef(index, sub, var=obj[sub])
    except KeyError:
        raise ObjectError(f"0x{index:04X} has no sub-index 0x{sub:02X} in the EDS") from None


def type_name(var) -> str:
    return _TYPE_NAMES.get(var.data_type, f"0x{var.data_type:04X}")


def parse_value(text: str, data_type: int):
    """Command-line text -> the Python value python-canopen expects."""
    if data_type in _INT_RANGES:
        low, high = _INT_RANGES[data_type]
        if data_type == dt.BOOLEAN and text.lower() in ("true", "on", "yes"):
            return 1
        if data_type == dt.BOOLEAN and text.lower() in ("false", "off", "no"):
            return 0
        try:
            value = int(text.replace("_", ""), 0)
        except ValueError:
            raise ObjectError(f"{text!r} is not an integer") from None
        if not low <= value <= high:
            raise ObjectError(f"{value} is out of range for {_TYPE_NAMES[data_type]} "
                              f"({low}..{high})")
        return value
    if data_type in (dt.REAL32, dt.REAL64):
        try:
            return float(text)
        except ValueError:
            raise ObjectError(f"{text!r} is not a number") from None
    if data_type in (dt.VISIBLE_STRING, dt.UNICODE_STRING):
        return text
    if data_type in (dt.OCTET_STRING, dt.DOMAIN):
        try:
            return bytes.fromhex(text.replace(":", " "))
        except ValueError:
            raise ObjectError(f"{text!r} is not hex bytes (e.g. 'de ad be ef')") from None
    raise ObjectError(f"cannot parse a value of data type 0x{data_type:04X}")


def format_value(value, data_type: Optional[int] = None) -> str:
    if isinstance(value, bool):
        return str(int(value))
    if isinstance(value, int):
        if data_type in (dt.INTEGER8, dt.INTEGER16, dt.INTEGER32, dt.INTEGER64) \
                or value < 0 or value < 10:
            return str(value)
        width = {dt.UNSIGNED8: 2, dt.UNSIGNED16: 4, dt.UNSIGNED64: 16}.get(data_type, 8)
        return f"{value} (0x{value:0{width}X})"
    if isinstance(value, float):
        return f"{value:g}"
    if isinstance(value, (bytes, bytearray)):
        return value.hex(" ") if value else "(empty)"
    return str(value)


def to_json_value(value):
    if isinstance(value, (bytes, bytearray)):
        return value.hex()
    return value


def set_file_value(value) -> str:
    """A value spelled so that parse_value() reads it back unchanged."""
    if isinstance(value, (bytes, bytearray)):
        return value.hex(" ")
    if isinstance(value, float):
        return repr(value)
    return str(value)


# --- bus access ------------------------------------------------------------

def _sdo_var(node, ref: ObjectRef):
    if ref.subindex is None:
        return node.sdo[ref.index]
    return node.sdo[ref.index][ref.subindex]


def read(node, ref: ObjectRef, raw_type: Optional[str] = None):
    """Read one variable. Objects missing from the EDS need ``raw_type``."""
    if ref.var is not None:
        return _sdo_var(node, ref).raw
    data = node.sdo.upload(ref.index, ref.subindex or 0)
    return decode_raw(data, raw_type or "hex")


def write(node, ref: ObjectRef, text: str, raw_type: Optional[str] = None):
    """Parse ``text`` for the object's type and download it. Returns the value."""
    if ref.var is not None:
        if "w" not in ref.var.access_type:
            raise ObjectError(f"{ref.label()} {ref.name} is {ref.var.access_type}, "
                              f"not writable")
        value = parse_value(text, ref.var.data_type)
        _sdo_var(node, ref).raw = value
        return value
    if raw_type is None:
        raise ObjectError(f"{ref.label()} is not in the EDS; give its type with --type")
    data, value = encode_raw(text, raw_type)
    node.sdo.download(ref.index, ref.subindex or 0, data)
    return value


def decode_raw(data: bytes, raw_type: str):
    fmt, _ = RAW_TYPES[raw_type]
    if fmt is not None:
        need = struct.calcsize(fmt)
        return struct.unpack(fmt, data[:need].ljust(need, b"\0"))[0]
    if raw_type == "str":
        return data.decode("ascii", errors="replace").rstrip("\0")
    return bytes(data)


def encode_raw(text: str, raw_type: str):
    if raw_type not in RAW_TYPES:
        raise ObjectError(f"unknown type {raw_type!r}; one of {', '.join(RAW_TYPES)}")
    fmt, data_type = RAW_TYPES[raw_type]
    value = parse_value(text, data_type)
    if fmt is not None:
        return struct.pack(fmt, value), value
    if raw_type == "str":
        return value.encode("ascii"), value
    return value, value


def variables(od) -> Iterator[ObjectRef]:
    """Every variable in the EDS, as ObjectRefs, in index order."""
    for index in sorted(od.keys() if hasattr(od, "keys") else (o.index for o in od.values())):
        obj = od[index]
        if _is_variable(obj):
            yield ObjectRef(obj.index, None, var=obj)
        else:
            for sub in sorted(obj.subindices):
                yield ObjectRef(obj.index, sub, var=obj[sub])


def is_readable(var) -> bool:
    return "r" in var.access_type or var.access_type == "const"


def is_config(ref: ObjectRef) -> bool:
    """Writable, persistent, safe to replay: what `dump --config` emits."""
    var = ref.var
    if var is None or "w" not in var.access_type or var.access_type == "const":
        return False
    if not is_readable(var):
        return False
    if ref.index in NON_CONFIG_INDICES or ref.index in PDO_RANGE:
        return False
    if getattr(var, "pdo_mappable", False):
        return False                   # process data (controlword, targets)
    if ref.subindex == 0 and hasattr(var, "parent") and \
            var.parent is not None and hasattr(var.parent, "subindices"):
        return False                   # "number of entries"
    if var.data_type == dt.DOMAIN:
        return False
    return True


def read_many(node, refs: Iterable[ObjectRef]):
    """Yield (ref, value, error) for each readable ref, never raising on aborts."""
    import canopen
    for ref in refs:
        if ref.var is not None and (not is_readable(ref.var) or ref.var.data_type == dt.DOMAIN):
            continue
        try:
            yield ref, read(node, ref), None
        except canopen.SdoAbortedError as exc:
            yield ref, None, exc


def parse_assignment(text: str):
    """'OBJECT=VALUE' -> (object text, value text). Names may contain spaces."""
    obj, sep, value = text.partition("=")
    if not sep or not obj.strip():
        raise ObjectError(f"expected OBJECT=VALUE, got {text!r}")
    return obj.strip(), value.strip()


def read_set_file(lines: Iterable[str]) -> list[tuple[str, str]]:
    """Parse a file written by `dump --config`: OBJECT=VALUE, '#' comments."""
    out = []
    for n, line in enumerate(lines, 1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        try:
            out.append(parse_assignment(line))
        except ObjectError as exc:
            raise ObjectError(f"line {n}: {exc}") from None
    return out
