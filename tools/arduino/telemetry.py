"""Decode telemetry from CDH into plain dicts.

Two kinds of telemetry arrive from the board:

  * CAN_FRAME  - a CAN frame CDH received from another board, forwarded untouched. Decoded by a
                 function registered for that CAN opcode.
  * local items - values CDH reports about itself (status, settings, link counters). Decoded by a
                 function registered for that telemetry id.

HOW TO ADD A DECODER (this is the whole job for a new sensor or board):

    @can_decoder(ops.OP_MY_NEW_OP)            # opcode from common/ops.h
    def _my_new_op(data: bytes) -> dict:
        (value,) = struct.unpack(">h", data[:2])
        return {"value": value}

Fields come back as plain numbers or strings so they can be logged and plotted. Opcodes with no
decoder are not an error: they come back as {"raw": "<hex>"} so no data is ever lost.

Byte order is big-endian everywhere, matching the CAN payload convention in common/soh.c.
Layouts must match the packers in common/ (soh.h) and the comments in common/ops.h.
Standard library only.
"""

import struct
from typing import Callable, Dict, Optional

import ops
import packet_proto as pp

CanDecoder = Callable[[bytes], dict]
LocalDecoder = Callable[[bytes], dict]

CAN_DECODERS: Dict[int, CanDecoder] = {}
LOCAL_DECODERS: Dict[int, LocalDecoder] = {}


def can_decoder(op: int):
    """Register a decoder for CAN opcode `op`."""
    def register(fn: CanDecoder) -> CanDecoder:
        CAN_DECODERS[op] = fn
        return fn
    return register


def local_decoder(tlm_id: int):
    """Register a decoder for CDH-local telemetry id `tlm_id`."""
    def register(fn: LocalDecoder) -> LocalDecoder:
        LOCAL_DECODERS[tlm_id] = fn
        return fn
    return register


def _need(data: bytes, n: int, what: str) -> None:
    if len(data) < n:
        raise ValueError(f"{what}: need {n} bytes, got {len(data)}")


# ---- CAN decoders (layouts from common/soh.h and common/ops.h) --------------------------------

RESET_CAUSES = ["unknown", "power_on", "brownout", "watchdog", "software", "external_pin",
                "lockup_other"]
SOH_VDD_INVALID = 0xFFFF
SOH_TEMP_INVALID = -128


@can_decoder(ops.OP_SOH_CORE)
def _soh_core(data: bytes) -> dict:
    _need(data, 8, "SOH core")
    uptime_s, vdd_mv, temp_c, ver_reset = struct.unpack(">IHbB", data[:8])
    cause = ver_reset & 0x0F
    return {
        "uptime_s": uptime_s,
        "vdd_mv": None if vdd_mv == SOH_VDD_INVALID else vdd_mv,
        "temp_c": None if temp_c == SOH_TEMP_INVALID else temp_c,
        "schema_version": ver_reset >> 4,
        "reset_cause": RESET_CAUSES[cause] if cause < len(RESET_CAUSES) else f"invalid({cause})",
    }


@can_decoder(ops.OP_SOH_CAN_STATS)
def _soh_can_stats(data: bytes) -> dict:
    _need(data, 8, "SOH CAN stats")
    tec, rec, flags, bus_off, err_irq, rx_overrun = struct.unpack(">BBBBHH", data[:8])
    return {"tec": tec, "rec": rec, "err_warning": bool(flags & 1), "err_passive": bool(flags & 2),
            "bus_off_count": bus_off, "error_irq_count": err_irq, "rx_overrun_count": rx_overrun}


@can_decoder(ops.OP_GNSS_POS)
def _gnss_pos(data: bytes) -> dict:
    _need(data, 12, "GNSS position")
    lat, lon, alt_cm = struct.unpack(">iii", data[:12])
    return {"lat_deg": lat * 1e-7, "lon_deg": lon * 1e-7, "alt_m": alt_cm / 100.0}


@can_decoder(ops.OP_GNSS_VEL)
def _gnss_vel(data: bytes) -> dict:
    _need(data, 12, "GNSS velocity")
    vx, vy, vz = struct.unpack(">iii", data[:12])
    return {"vx_cm_s": vx, "vy_cm_s": vy, "vz_cm_s": vz}


@can_decoder(ops.OP_GNSS_TIME)
def _gnss_time(data: bytes) -> dict:
    _need(data, 6, "GNSS time")
    week, tow = struct.unpack(">HI", data[:6])
    return {"gps_week": week, "time_of_week": tow}


# ---- CDH-local decoders (layouts from apps/CDH/UART/src/main.c) -------------------------------

CDH_MODES = ["SAFE", "STANDBY", "DOWNLINK", "EXPERIMENT", "PHOENIX"]
CDH_FAULTS = ["none", "boot_failed", "thread_hung"]


@local_decoder(pp.Tlm.STATUS)
def _status(data: bytes) -> dict:
    d = pp.parse_status_block(data)
    d["mode"] = CDH_MODES[d["state"]] if d["state"] < len(CDH_MODES) else f"unknown({d['state']})"
    d["fault"] = (CDH_FAULTS[d["error_flags"]] if d["error_flags"] < len(CDH_FAULTS)
                  else f"unknown({d['error_flags']})")
    return d


@local_decoder(pp.Tlm.SETTINGS)
def _settings(data: bytes) -> dict:
    _need(data, 6, "settings")
    tmin, tmax, batt = struct.unpack(">hhH", data[:6])
    return {"temp_safe_min_c": tmin, "temp_safe_max_c": tmax, "battery_safe_pct": batt}


@local_decoder(pp.Tlm.LINK_STATS)
def _link_stats(data: bytes) -> dict:
    _need(data, 16, "link stats")
    fwd, qdrop, rxdrop, crc = struct.unpack(">IIII", data[:16])
    return {"can_forwarded": fwd, "can_queue_dropped": qdrop, "uart_rx_dropped": rxdrop,
            "frame_crc_errors": crc}


# ---- Entry points -----------------------------------------------------------------------------

def decode_can(src: int, op: int, ts_ms: int, data: bytes) -> dict:
    """Build a log record for one CAN frame."""
    rec = {"kind": "can", "name": ops.name_of(op), "op": op, "src": src, "cdh_ms": ts_ms}
    fn = CAN_DECODERS.get(op)
    if fn is None:
        rec["raw"] = data.hex()
        return rec
    try:
        rec.update(fn(data))
    except (ValueError, struct.error) as e:
        rec["raw"] = data.hex()
        rec["decode_error"] = str(e)
    return rec


def decode_local(tlm_id: int, data: bytes) -> dict:
    """Build a log record for a CDH-local item. `data` excludes the id byte."""
    try:
        name = pp.Tlm(tlm_id).name.lower()
    except ValueError:
        name = f"tlm_0x{tlm_id:02X}"
    rec = {"kind": "local", "name": name, "tlm_id": tlm_id}
    fn = LOCAL_DECODERS.get(tlm_id)
    if fn is None:
        rec["raw"] = data.hex()
        return rec
    try:
        rec.update(fn(data))
    except (ValueError, struct.error) as e:
        rec["raw"] = data.hex()
        rec["decode_error"] = str(e)
    return rec


def decode_frame(frame: pp.Frame) -> Optional[dict]:
    """Decode a TELEMETRY frame, or return None if it is not one or is empty."""
    if frame.type != pp.MsgType.TELEMETRY or not frame.payload:
        return None
    tlm_id, body = frame.payload[0], frame.payload[1:]
    if tlm_id == pp.Tlm.CAN_FRAME:
        try:
            c = pp.parse_can_block(body)
        except ValueError as e:
            return {"kind": "error", "name": "can_frame", "decode_error": str(e),
                    "raw": body.hex()}
        return decode_can(c["src"], c["op"], c["ts_ms"], c["data"])
    return decode_local(tlm_id, body)
