import canopen
import pytest
from canopen.objectdictionary import datatypes as dt

from canopen_node_tools import objects as o
from canopen_node_tools.connection import PACKAGED_EDS


@pytest.fixture(scope="module")
def od():
    return canopen.import_od(str(PACKAGED_EDS), node_id=0x10)


@pytest.mark.parametrize("text,index,sub", [
    ("6083", 0x6083, None),
    ("0x6083", 0x6083, None),
    ("6083h", 0x6083, None),
    ("2002:1", 0x2002, 1),
    ("0x1018:0x02", 0x1018, 2),
    ("1018h:04h", 0x1018, 4),
])
def test_parse_numeric_ref(od, text, index, sub):
    ref = o.parse_ref(text, od)
    assert (ref.index, ref.subindex) == (index, sub)
    assert ref.var is not None


def test_parse_ref_by_name(od):
    ref = o.parse_ref("producer heartbeat time", od)
    assert ref.index == 0x1017 and ref.var is not None
    ref = o.parse_ref("Identity object.Serial number", od)
    assert (ref.index, ref.subindex) == (0x1018, 4)
    assert ref.name == "Identity object.Serial number"


def test_parse_ref_container_and_unknown(od):
    ref = o.parse_ref("1018", od)
    assert ref.container is not None and ref.var is None
    ref = o.parse_ref("5FFF:3", od)                    # not in the EDS: raw access
    assert ref.var is None and ref.container is None
    with pytest.raises(o.ObjectError):
        o.parse_ref("1017:1", od)                       # variable has no sub-index
    with pytest.raises(o.ObjectError):
        o.parse_ref("1018:9", od)
    with pytest.raises(o.ObjectError):
        o.parse_ref("no such thing", od)


@pytest.mark.parametrize("text,data_type,value", [
    ("8000", dt.UNSIGNED32, 8000),
    ("0x1F40", dt.UNSIGNED32, 8000),
    ("1_000", dt.UNSIGNED16, 1000),
    ("-5", dt.INTEGER32, -5),
    ("true", dt.BOOLEAN, 1),
    ("1.5", dt.REAL32, 1.5),
    ("hello", dt.VISIBLE_STRING, "hello"),
    ("de ad be ef", dt.OCTET_STRING, b"\xde\xad\xbe\xef"),
])
def test_parse_value(text, data_type, value):
    assert o.parse_value(text, data_type) == value


@pytest.mark.parametrize("text,data_type", [
    ("256", dt.UNSIGNED8),
    ("-1", dt.UNSIGNED32),
    ("40000", dt.INTEGER16),
    ("abc", dt.UNSIGNED32),
    ("zz", dt.OCTET_STRING),
])
def test_parse_value_rejects(text, data_type):
    with pytest.raises(o.ObjectError):
        o.parse_value(text, data_type)


def test_raw_types_round_trip():
    data, value = o.encode_raw("-2", "i16")
    assert data == b"\xfe\xff" and o.decode_raw(data, "i16") == value == -2
    assert o.decode_raw(b"abc\0", "str") == "abc"


def test_config_selection(od):
    cfg = {(r.index, r.subindex) for r in o.variables(od) if o.is_config(r)}
    assert (0x1017, None) in cfg                       # heartbeat: config
    assert (0x6083, None) in cfg                       # profile acceleration
    assert (0x6040, None) not in cfg                   # controlword: process data
    assert (0x6041, None) not in cfg                   # statusword: read-only
    assert not any(i in (0x1010, 0x1011, 0x2100, 0x2101) for i, _ in cfg)
    assert not any(0x1400 <= i < 0x1C00 for i, _ in cfg)
    assert not any(s == 0 for _, s in cfg)


def test_set_file_round_trip():
    text = "# a comment\n0x6083:00=8000  # Profile acceleration\n\nIdentity object.Serial number = 7\n"
    assert o.read_set_file(text.splitlines()) == [
        ("0x6083:00", "8000"), ("Identity object.Serial number", "7")]
    with pytest.raises(o.ObjectError, match="line 1"):
        o.read_set_file(["nonsense"])
