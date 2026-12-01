"""canopen-node: inspect, configure, drive and update a CANopen CiA 402 node."""
from __future__ import annotations

import argparse
import json
import os
import struct
import sys
import time
from pathlib import Path

import can
import canopen

from . import __version__, cia402, objects, ota
from .connection import BusConfig, connect_network, default_eds, open_node

EXIT_OK = 0
EXIT_FAILED = 1          # the operation ran and did not succeed
EXIT_USAGE = 2           # bad arguments (argparse also uses 2)
EXIT_BUS = 3             # no interface, no answer, timeout
EXIT_ABORT = 4           # the node answered with an SDO abort

NMT_STATES = {
    "start": "OPERATIONAL",
    "stop": "STOPPED",
    "pre-operational": "PRE-OPERATIONAL",
    "reset": "RESET",
    "reset-communication": "RESET COMMUNICATION",
}

EMCY_NAMES = {
    0x0000: "no error",
    0x2310: "continuous over-current",
    0x3210: "DC link over-voltage",
    0x3220: "DC link under-voltage",
    0x7305: "incremental encoder fault",
    0x8110: "CAN overrun",
    0x8120: "CAN error passive",
    0x8130: "heartbeat lost",
    0x8140: "recovered from bus-off",
    0x8210: "PDO not processed (length error)",
    0xFF01: "motor stalled",
    0xFF02: "firmware update failed",
}


class UsageError(Exception):
    pass


def _env_int(name: str, default: int) -> int:
    value = os.environ.get(name)
    if value is None:
        return default
    try:
        return int(value, 0)
    except ValueError:
        raise UsageError(f"{name}={value!r} is not an integer") from None


def _node_id(text: str) -> int:
    value = int(text, 0)
    if not 1 <= value <= 127:
        raise argparse.ArgumentTypeError("node-id must be 1..127")
    return value


# --- output ----------------------------------------------------------------

class Out:
    def __init__(self, as_json: bool, quiet: bool = False):
        self.json = as_json
        self.quiet = quiet

    def line(self, text: str = ""):
        if not self.json:
            print(text)

    def info(self, text: str):
        """Progress chatter: stderr, so stdout stays clean for scripts."""
        if not self.quiet:
            print(text, file=sys.stderr)

    def data(self, obj):
        if self.json:
            print(json.dumps(obj, indent=2, default=objects.to_json_value))


def _axes(node, wanted: str) -> list[int]:
    present = [a for a in range(1, 9)
               if cia402.axis_index(cia402.STATUSWORD, a) in node.object_dictionary]
    if not present:
        raise UsageError("the EDS has no CiA 402 statusword (6041h); is this a drive?")
    if wanted == "all":
        return present
    axis = int(wanted)
    if axis not in present:
        raise UsageError(f"axis {axis} is not in the EDS (axes: "
                         f"{', '.join(map(str, present))})")
    return [axis]


def _rw(node):
    def read(index):
        return node.sdo[index].raw

    def write(index, value):
        node.sdo[index].raw = value
    return read, write


def _opt_read(node, index, sub=None):
    """Read an object if the EDS has it and the node answers; else None."""
    try:
        if index not in node.object_dictionary:
            return None
        v = node.sdo[index] if sub is None else node.sdo[index][sub]
        return v.raw
    except (canopen.SdoAbortedError, KeyError):
        return None


# --- commands --------------------------------------------------------------

def cmd_scan(args, out: Out) -> int:
    cfg = _bus_config(args)
    network = connect_network(cfg)
    found = []
    try:
        network.scanner.search()
        time.sleep(args.wait)
        for nid in sorted(network.scanner.nodes):
            node = network.add_node(nid, None)
            node.sdo.RESPONSE_TIMEOUT = cfg.sdo_timeout
            entry = {"node_id": nid}
            try:
                entry["device_type"] = struct.unpack("<I", node.sdo.upload(0x1000, 0)[:4])[0]
                entry["device_name"] = node.sdo.upload(0x1008, 0).decode(
                    "ascii", errors="replace").rstrip("\0")
            except Exception as exc:
                entry["error"] = str(exc)
            found.append(entry)
    finally:
        network.disconnect()

    out.data(found)
    if not found:
        out.line("no nodes answered")
        return EXIT_FAILED
    for e in found:
        if "error" in e:
            out.line(f"0x{e['node_id']:02X} ({e['node_id']:3d})  no SDO answer: {e['error']}")
        else:
            profile = e["device_type"] & 0xFFFF
            out.line(f"0x{e['node_id']:02X} ({e['node_id']:3d})  "
                     f"device type 0x{e['device_type']:08X} (CiA {profile})  "
                     f"{e['device_name']}")
    return EXIT_OK


def cmd_info(args, out: Out) -> int:
    with open_node(_bus_config(args)) as node:
        sdo = node.sdo
        info = {
            "node_id": node.id,
            "device_type": sdo[0x1000].raw,
            "device_name": _opt_read(node, 0x1008),
            "hardware_version": _opt_read(node, 0x1009),
            "software_version": _opt_read(node, 0x100A),
            "vendor_id": sdo[0x1018][1].raw,
            "product_code": _opt_read(node, 0x1018, 2),
            "revision": _opt_read(node, 0x1018, 3),
            "serial": _opt_read(node, 0x1018, 4),
            "error_register": sdo[0x1001].raw,
            "heartbeat_ms": _opt_read(node, 0x1017),
            "firmware_slot": _opt_read(node, ota.CTRL, ota.SUB_SLOT),
            "firmware_version": _opt_read(node, ota.CTRL, ota.SUB_VERSION),
            "axes": [],
            "error_history": [],
        }
        axes = []
        try:
            axes = _axes(node, "all")
        except UsageError:
            pass
        for a in axes:
            sw = sdo[cia402.axis_index(cia402.STATUSWORD, a)].raw
            info["axes"].append({"axis": a, "statusword": sw,
                                 "state": cia402.decode_state(sw),
                                 "flags": cia402.statusword_flags(sw)})
        count = _opt_read(node, 0x1003, 0) or 0
        for i in range(1, count + 1):
            v = _opt_read(node, 0x1003, i)
            if v is not None:
                info["error_history"].append({"code": v & 0xFFFF,
                                              "info": (v >> 16) & 0xFFFF,
                                              "text": EMCY_NAMES.get(v & 0xFFFF, "")})

    out.data(info)
    dtype = info["device_type"]
    out.line(f"node 0x{node.id:02X}  {info['device_name'] or ''}")
    out.line(f"  device type    0x{dtype:08X} (CiA {dtype & 0xFFFF}, "
             f"additional info 0x{dtype >> 16:04X})")
    out.line(f"  versions       hw {info['hardware_version']}  sw {info['software_version']}")
    ident = "  ".join(f"{k} 0x{info[key]:08X}" for k, key in
                      (("vendor", "vendor_id"), ("product", "product_code"),
                       ("rev", "revision"), ("serial", "serial"))
                      if info[key] is not None)
    out.line(f"  identity       {ident}")
    if info["firmware_slot"] is not None:
        out.line(f"  firmware       {info['firmware_version']} in {info['firmware_slot']}")
    out.line(f"  heartbeat      {info['heartbeat_ms']} ms")
    out.line(f"  error register 0x{info['error_register']:02X}")
    for ax in info["axes"]:
        flags = f"  [{', '.join(ax['flags'])}]" if ax["flags"] else ""
        out.line(f"  axis {ax['axis']}         0x{ax['statusword']:04X} {ax['state']}{flags}")
    if info["error_history"]:
        out.line("  error history (newest first)")
        for e in info["error_history"]:
            out.line(f"    0x{e['code']:04X} {e['text']}  info 0x{e['info']:04X}")
    return EXIT_OK


def cmd_get(args, out: Out) -> int:
    results = []
    with open_node(_bus_config(args)) as node:
        od = node.object_dictionary
        for text in args.objects:
            ref = objects.parse_ref(text, od)
            refs = [ref]
            if ref.container is not None:
                refs = [objects.ObjectRef(ref.index, s, var=ref.container[s])
                        for s in sorted(ref.container.subindices)]
            for r in refs:
                if r.var is not None and not objects.is_readable(r.var):
                    raise objects.ObjectError(f"{r.label()} {r.name} is write-only")
                value = objects.read(node, r, args.type)
                dtype = r.var.data_type if r.var is not None else \
                    objects.RAW_TYPES.get(args.type or "hex")[1]
                results.append({"object": r.label(), "name": r.name, "value": value})
                if args.value_only:
                    out.line(objects.set_file_value(value))
                else:
                    out.line(f"{r.label()}  {r.name or '(not in EDS)':<34} "
                             f"{objects.format_value(value, dtype)}")
    out.data(results)
    return EXIT_OK


def _assignments(args) -> list[tuple[str, str]]:
    pairs = [objects.parse_assignment(a) for a in args.assignments]
    if args.file:
        if args.file == "-":
            pairs += objects.read_set_file(sys.stdin)
        else:
            with open(args.file, encoding="utf-8") as fh:
                pairs += objects.read_set_file(fh)
    if not pairs:
        raise UsageError("nothing to set: give OBJECT=VALUE or --file")
    return pairs


def cmd_set(args, out: Out) -> int:
    pairs = _assignments(args)
    results = []
    status = EXIT_OK
    with open_node(_bus_config(args)) as node:
        od = node.object_dictionary
        refs = []
        for obj_text, value_text in pairs:          # validate everything first
            ref = objects.parse_ref(obj_text, od)
            if ref.container is not None:
                raise objects.ObjectError(f"{obj_text} is a record; give a sub-index")
            if ref.var is not None:
                objects.parse_value(value_text, ref.var.data_type)
            refs.append((ref, value_text))

        for ref, value_text in refs:
            value = objects.write(node, ref, value_text, args.type)
            entry = {"object": ref.label(), "name": ref.name, "value": value}
            if not args.no_verify and ref.var is not None and objects.is_readable(ref.var):
                back = objects.read(node, ref)
                entry["read_back"] = back
                if back != value and not (isinstance(value, float) and
                                          abs(back - value) <= 1e-6 * max(1, abs(value))):
                    status = EXIT_FAILED
                    out.info(f"{ref.label()} wrote {value!r} but reads back {back!r}")
            results.append(entry)
            out.line(f"{ref.label()}  {ref.name or '(not in EDS)':<34} = "
                     f"{objects.format_value(value, ref.var.data_type if ref.var else None)}")

        if args.save:
            _store(node)
            out.line("stored to non-volatile memory (1010h:01)")
    out.data(results)
    return status


def _store(node):
    node.sdo[0x1010][1].raw = struct.unpack("<I", b"save")[0]


def cmd_dump(args, out: Out) -> int:
    rows = []
    with open_node(_bus_config(args)) as node:
        refs = [r for r in objects.variables(node.object_dictionary)
                if not args.config or objects.is_config(r)]
        for ref, value, err in objects.read_many(node, refs):
            if err is not None:
                if not args.config:
                    rows.append({"object": ref.label(), "name": ref.name, "error": str(err)})
                continue
            rows.append({"object": ref.label(), "name": ref.name, "value": value,
                         "type": objects.type_name(ref.var), "access": ref.var.access_type})

    out.data(rows)
    if args.config and not out.json:
        print(f"# canopen-node configuration of node 0x{args.node:02X}, "
              f"{time.strftime('%Y-%m-%d %H:%M:%S')}")
        print("# replay with: canopen-node set --file FILE --save")
    for r in rows:
        if args.config:
            out.line(f"{r['object']}={objects.set_file_value(r['value'])}  # {r['name']}")
        elif "error" in r:
            out.line(f"{r['object']}  {r['name']:<34} <{r['error']}>")
        else:
            out.line(f"{r['object']}  {r['name']:<34} {r['access']:<5} "
                     f"{objects.format_value(r['value'])}")
    return EXIT_OK


def cmd_save(args, out: Out) -> int:
    with open_node(_bus_config(args)) as node:
        _store(node)
    out.line("parameters stored (1010h:01)")
    out.data({"stored": True})
    return EXIT_OK


def cmd_restore(args, out: Out) -> int:
    with open_node(_bus_config(args)) as node:
        node.sdo[0x1011][1].raw = struct.unpack("<I", b"load")[0]
    out.line("defaults restored (1011h:01); they take effect after a reset")
    out.data({"restored": True})
    return EXIT_OK


def cmd_nmt(args, out: Out) -> int:
    with open_node(_bus_config(args)) as node:
        node.nmt.send_command({"start": 0x01, "stop": 0x02, "pre-operational": 0x80,
                               "reset": 0x81, "reset-communication": 0x82}[args.command])
        state = None
        if args.command not in ("reset", "reset-communication"):
            try:
                node.nmt.wait_for_heartbeat(timeout=2.0)
                state = node.nmt.state
            except canopen.nmt.NmtError:
                pass
    out.line(f"sent NMT {args.command}" + (f"; node reports {state}" if state else ""))
    out.data({"command": args.command, "state": state})
    return EXIT_OK


def cmd_state(args, out: Out) -> int:
    rows = []
    status = EXIT_OK
    with open_node(_bus_config(args)) as node:
        read, write = _rw(node)
        for axis in _axes(node, args.axis):
            row = {"axis": axis}
            try:
                if args.target is None:
                    pass
                elif args.target == "quick-stop":
                    cia402.quick_stop(read, write, axis, timeout=args.timeout)
                elif args.target == "fault-reset":
                    cia402.fault_reset(read, write, axis, timeout=args.timeout)
                else:
                    target = cia402.TARGETS[args.target]
                    if args.clear_fault:
                        cia402.fault_reset(read, write, axis, timeout=args.timeout)
                    cia402.drive_to(
                        read, write, axis, target, timeout=args.timeout,
                        on_step=lambda s, cw, a=axis: out.info(
                            f"axis {a}: {s} -> controlword 0x{cw:04X}"))
            except cia402.FaultError:
                row["error"] = ("in FAULT; run 'canopen-node state fault-reset' or "
                                "add --clear-fault")
                status = EXIT_FAILED
            except cia402.Cia402Error as exc:
                row["error"] = str(exc)
                status = EXIT_FAILED
            sw = read(cia402.axis_index(cia402.STATUSWORD, axis))
            row.update(statusword=sw, state=cia402.decode_state(sw),
                       flags=cia402.statusword_flags(sw))
            rows.append(row)
    out.data(rows)
    for r in rows:
        line = f"axis {r['axis']}: {r['state']:<22} (0x{r['statusword']:04X})"
        if r.get("error"):
            line += f"  error: {r['error']}"
        out.line(line)
    return status


def _progress(out: Out):
    t0 = time.monotonic()
    last = [0.0]

    def report(sent, total):
        now = time.monotonic()
        if sent != total and now - last[0] < 0.5:
            return
        last[0] = now
        rate = sent / max(now - t0, 1e-6) / 1024
        if not out.quiet and not out.json:
            end = "\n" if sent == total else ""
            print(f"\r  {100 * sent / total:5.1f} %  {sent // 1024} / {total // 1024} KiB"
                  f"  {rate:.1f} KiB/s", end=end, file=sys.stderr, flush=True)
    return report


def cmd_ota_flash(args, out: Out) -> int:
    data = Path(args.image).read_bytes()
    info = ota.inspect_image(data, check_format=not args.force)
    desc = f"{info.project} {info.version}" if info.version else "image"
    out.info(f"{desc}: {info.size} bytes, CRC-32 0x{info.crc32:08X}")

    with open_node(_bus_config(args)) as node:
        if args.disable_axes:
            read, write = _rw(node)
            for axis in ota.powered_axes(node):
                out.info(f"axis {axis}: disabling the power stage")
                cia402.drive_to(read, write, axis, cia402.SWITCH_ON_DISABLED)
        st = ota.read_status(node)
        out.info(f"node runs {st['running_version']} from {st['running_slot']}")
        result = ota.flash(node, data, block=not args.no_block,
                           confirm_image=not args.no_confirm, wait=not args.no_wait,
                           erase_timeout=args.erase_timeout,
                           reboot_timeout=args.reboot_timeout,
                           progress=_progress(out), log=out.info)

    summary = {"before": {"version": result.before_version, "slot": result.before_slot},
               "after": {"version": result.after_version, "slot": result.after_slot},
               "confirmed": result.confirmed}
    out.data(summary)
    if args.no_wait:
        out.line(f"image activated; the node is rebooting. Confirm with "
                 f"'canopen-node ota confirm' within {st['confirm_timeout_s']} s "
                 "or it rolls back.")
    elif not result.confirmed:
        out.line(f"now running {result.after_version} from {result.after_slot}, "
                 f"NOT confirmed: it reverts to {result.before_version} in "
                 f"{st['confirm_timeout_s']} s")
    else:
        out.line(f"updated {result.before_version} ({result.before_slot}) -> "
                 f"{result.after_version} ({result.after_slot}), confirmed")
    return EXIT_OK


def cmd_ota_status(args, out: Out) -> int:
    with open_node(_bus_config(args)) as node:
        st = ota.read_status(node)
    out.data(st)
    out.line(f"running   {st['running_version']} from {st['running_slot']}")
    out.line(f"status    {st['status_text']} (0x{st['status']:02X})")
    if st["status"] == ota.ST_RECEIVING:
        out.line(f"progress  {st['bytes_received']} of {st['image_size']} bytes")
    out.line(f"rollback  after {st['confirm_timeout_s']} s without confirmation")
    return EXIT_OK


def cmd_ota_confirm(args, out: Out) -> int:
    with open_node(_bus_config(args)) as node:
        ota.confirm(node)
        st = ota.read_status(node)
    out.line(f"confirmed {st['running_version']} in {st['running_slot']}")
    out.data(st)
    return EXIT_OK


def cmd_ota_abort(args, out: Out) -> int:
    with open_node(_bus_config(args)) as node:
        ota.abort(node)
        st = ota.read_status(node)
    out.line(f"aborted; status {st['status_text']}")
    out.data(st)
    return EXIT_OK


# --- argument parsing ------------------------------------------------------

def _bus_config(args) -> BusConfig:
    return BusConfig(channel=args.channel, interface=args.interface,
                     bitrate=args.bitrate, node_id=args.node, eds=args.eds,
                     sdo_timeout=args.sdo_timeout)


def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group("bus options (also accepted before the command)")
    # SUPPRESS lets the same option appear before or after the command
    # without the subparser's default clobbering the earlier value.
    sup = argparse.SUPPRESS
    g.add_argument("-c", "--channel", default=sup,
                   help="CAN interface (default: $CANOPEN_CHANNEL or can0)")
    g.add_argument("-i", "--interface", default=sup,
                   help="python-can interface type (default: $CANOPEN_INTERFACE or socketcan)")
    g.add_argument("-b", "--bitrate", type=int, default=sup,
                   help="bit rate, for interfaces that set it themselves; SocketCAN "
                        "takes it from the link (default: $CANOPEN_BITRATE or 500000)")
    g.add_argument("-n", "--node", type=_node_id, default=sup,
                   help="node-id, 1..127 (default: $CANOPEN_NODE or 0x10)")
    g.add_argument("-e", "--eds", default=sup,
                   help="EDS file (default: $CANOPEN_EDS or the packaged robocar EDS)")
    g.add_argument("-t", "--sdo-timeout", type=float, default=sup,
                   help="seconds to wait for each SDO response (default: 1.0)")
    g.add_argument("-j", "--json", action="store_true", default=sup,
                   help="machine-readable output on stdout")
    g.add_argument("-q", "--quiet", action="store_true", default=sup,
                   help="no progress messages on stderr")

    ap = argparse.ArgumentParser(
        prog="canopen-node", parents=[common],
        description="Inspect, configure, drive and update a CANopen CiA 402 node "
                    "over SocketCAN.",
        epilog="See canopen-node(1) for object references, value syntax and exit codes.")
    ap.add_argument("-V", "--version", action="version",
                    version=f"%(prog)s {__version__} (python-canopen {canopen.__version__})")
    sub = ap.add_subparsers(dest="command", metavar="COMMAND")
    sub.required = True

    def add(name, func, help_text, **kw):
        p = sub.add_parser(name, parents=[common], help=help_text,
                           description=help_text, **kw)
        if func is not None:
            p.set_defaults(func=func)
        return p

    p = add("scan", cmd_scan, "list the nodes that answer on the bus")
    p.add_argument("--wait", type=float, default=1.0, help="seconds to listen (default 1)")

    add("info", cmd_info, "identity, versions, axis states and error history")

    p = add("get", cmd_get, "read objects")
    p.add_argument("objects", nargs="+", metavar="OBJECT")
    p.add_argument("--type", choices=sorted(objects.RAW_TYPES),
                   help="how to decode an object that is not in the EDS")
    p.add_argument("-r", "--value-only", action="store_true",
                   help="print only the value, for scripts")

    p = add("set", cmd_set, "write objects")
    p.add_argument("assignments", nargs="*", metavar="OBJECT=VALUE")
    p.add_argument("-f", "--file", help="read OBJECT=VALUE lines from FILE ('-' for stdin)")
    p.add_argument("--type", choices=sorted(objects.RAW_TYPES),
                   help="how to encode an object that is not in the EDS")
    p.add_argument("--save", action="store_true", help="store to non-volatile memory after")
    p.add_argument("--no-verify", action="store_true", help="do not read values back")

    p = add("dump", cmd_dump, "read every readable object in the EDS")
    p.add_argument("--config", action="store_true",
                   help="only persistent configuration, in 'set --file' format")

    add("save", cmd_save, "store parameters to non-volatile memory (1010h)")
    add("restore-defaults", cmd_restore, "restore factory defaults (1011h)")

    p = add("nmt", cmd_nmt, "send an NMT command")
    p.add_argument("command", choices=list(NMT_STATES))

    p = add("state", cmd_state,
            "show the CiA 402 state of each axis, or move it to TARGET")
    p.add_argument("target", nargs="?",
                   choices=list(cia402.TARGETS) + ["quick-stop", "fault-reset"])
    p.add_argument("-a", "--axis", default="all", help="1, 2, ... or all (default)")
    p.add_argument("--clear-fault", action="store_true",
                   help="reset a latched fault before walking to TARGET")
    p.add_argument("--timeout", type=float, default=2.0, help="seconds per axis (default 2)")

    p = add("ota", None, "firmware update over CAN with automatic rollback")
    osub = p.add_subparsers(dest="ota_command", metavar="ACTION")
    osub.required = True

    def add_ota(name, func, help_text):
        q = osub.add_parser(name, parents=[common], help=help_text, description=help_text)
        q.set_defaults(func=func)
        return q

    q = add_ota("flash", cmd_ota_flash, "send, activate, and confirm a new image")
    q.add_argument("image", help="application .bin produced by idf.py build")
    q.add_argument("--no-confirm", action="store_true",
                   help="leave the new image unconfirmed so that the node rolls back")
    q.add_argument("--no-wait", action="store_true",
                   help="return after activation; confirm later with 'ota confirm'")
    q.add_argument("--no-block", action="store_true",
                   help="segmented SDO instead of block transfer")
    q.add_argument("--disable-axes", action="store_true",
                   help="switch powered axes to SWITCH ON DISABLED first")
    q.add_argument("--force", action="store_true",
                   help="send a file that does not look like an ESP-IDF image")
    q.add_argument("--erase-timeout", type=float, default=15.0, metavar="S")
    q.add_argument("--reboot-timeout", type=float, default=30.0, metavar="S")
    add_ota("status", cmd_ota_status, "show update status and the running image")
    add_ota("confirm", cmd_ota_confirm, "mark the running image good")
    add_ota("abort", cmd_ota_abort, "abandon an update in progress")
    return ap


def parse_args(argv=None):
    args = build_parser().parse_args(argv)
    defaults = {
        "channel": os.environ.get("CANOPEN_CHANNEL", "can0"),
        "interface": os.environ.get("CANOPEN_INTERFACE", "socketcan"),
        "bitrate": _env_int("CANOPEN_BITRATE", 500000),
        "node": _env_int("CANOPEN_NODE", 0x10),
        "eds": default_eds(),
        "sdo_timeout": 1.0,
        "json": False,
        "quiet": False,
    }
    for key, value in defaults.items():
        if not hasattr(args, key):
            setattr(args, key, value)
    if not 1 <= args.node <= 127:
        raise UsageError(f"node-id 0x{args.node:X} is outside 1..127")
    return args


def main(argv=None) -> int:
    try:
        args = parse_args(argv)
    except UsageError as exc:
        print(f"canopen-node: {exc}", file=sys.stderr)
        return EXIT_USAGE
    out = Out(args.json, args.quiet)

    def fail(code, msg, hint=None):
        print(f"canopen-node: {msg}", file=sys.stderr)
        if hint and not args.quiet:
            print(f"  hint: {hint}", file=sys.stderr)
        return code

    try:
        return args.func(args, out)
    except (UsageError, objects.ObjectError) as exc:
        return fail(EXIT_USAGE, str(exc))
    except ota.OtaError as exc:
        return fail(EXIT_FAILED, str(exc))
    except canopen.SdoAbortedError as exc:
        return fail(EXIT_ABORT, f"node 0x{args.node:02X} refused: {exc}")
    except canopen.SdoCommunicationError as exc:
        return fail(EXIT_BUS, f"no answer from node 0x{args.node:02X}: {exc}",
                    f"is it powered, at node-id 0x{args.node:02X}, and on a bus with "
                    "the same bit rate? 'canopen-node scan' lists who answers")
    except FileNotFoundError as exc:
        return fail(EXIT_USAGE, str(exc))
    except (OSError, can.CanError) as exc:
        return fail(EXIT_BUS, f"{args.channel}: {getattr(exc, 'strerror', None) or exc}",
                    f"is the interface up? 'ip -details link show {args.channel}'; "
                    f"'systemctl start canopen-node-tools@{args.channel}' brings it up")
    except KeyboardInterrupt:
        return fail(130, "interrupted")


if __name__ == "__main__":
    sys.exit(main())
