"""Framed packet protocol for the laptop <-> ESP32 <-> CDH link.

Wire format (all multi-byte fields big-endian, matching the CAN payload convention):

    Sync(2)=A5 5A | Flags(1) | Length(1) | Type(1) | Seq(1) | Payload(0..64) | CRC16(2)

CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout) computed over
Flags through the last payload byte, and transmitted big-endian.

This module is the reference implementation; the C code on CDH should match its test vectors.
Standard library only.
"""

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import List, Tuple

SYNC = b"\xA5\x5A"
MAX_PAYLOAD = 64
HEADER_LEN = 6   # sync(2) + flags + length + type + seq
CRC_LEN = 2
MIN_STREAM_PERIOD_MS = 100
MIN_TLM_PERIOD_MS = 100
CAN_TLM_HDR_LEN = 8          # tlm_id, src, op(2), cdh_uptime_ms(4)
CAN_TLM_MAX_DATA = MAX_PAYLOAD - CAN_TLM_HDR_LEN


class MsgType(IntEnum):
    COMMAND = 0x01
    RESPONSE = 0x02
    TELEMETRY = 0x03


class Cmd(IntEnum):
    PING = 0x01
    STATUS_REQ = 0x02
    SET_SETTING = 0x03
    STREAM_CTRL = 0x04
    SET_LED = 0x05
    CAN_FWD = 0x06      # enable u8, op_min u16, op_max u16
    TLM_CTRL = 0x07     # tlm_id u8, period_ms u16 (0 = off)
    GET_TLM = 0x08      # tlm_id u8
    GET_CAN = 0x09      # src u8 (0xFF = any), op u16


class Status(IntEnum):
    OK = 0x00
    UNKNOWN_CMD = 0x01
    BAD_ARGS = 0x02
    BUSY = 0x03
    BAD_SETTING = 0x04
    NOT_FOUND = 0x05


class Tlm(IntEnum):
    STATUS = 0x01
    CAN_FRAME = 0x10    # a CAN frame CDH received: src, op, cdh_uptime_ms, data
    SETTINGS = 0x20
    LINK_STATS = 0x21


# Status block: uptime_s (u32), state (u8), error_flags (u8). Placeholder until CDH data is defined.
STATUS_BLOCK_FMT = ">IBB"
STATUS_BLOCK_LEN = struct.calcsize(STATUS_BLOCK_FMT)


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes
    flags: int = 0


def build_frame(msg_type: int, seq: int, payload: bytes = b"", flags: int = 0) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload {len(payload)} B exceeds MAX_PAYLOAD ({MAX_PAYLOAD})")
    body = bytes([flags, len(payload), msg_type, seq & 0xFF]) + bytes(payload)
    return SYNC + body + struct.pack(">H", crc16_ccitt(body))


class FrameParser:
    """Streaming frame parser.

    Feed it whatever bytes arrive (any chunking). It returns complete, CRC-valid frames and
    resynchronizes on garbage by scanning for the next sync marker.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.length_errors = 0
        self.resyncs = 0   # bytes discarded while hunting for sync

    def feed(self, data: bytes) -> List[Frame]:
        self._buf.extend(data)
        frames: List[Frame] = []
        buf = self._buf

        while True:
            idx = buf.find(SYNC)
            if idx < 0:
                # Keep a trailing byte that could be the first half of a sync marker.
                keep = 1 if buf and buf[-1] == SYNC[0] else 0
                self.resyncs += len(buf) - keep
                del buf[:len(buf) - keep]
                break
            if idx > 0:
                self.resyncs += idx
                del buf[:idx]

            if len(buf) < HEADER_LEN:
                break   # need more bytes for the header

            length = buf[3]
            if length > MAX_PAYLOAD:
                self.length_errors += 1
                del buf[:1]   # false sync; move past it
                continue

            total = HEADER_LEN + length + CRC_LEN
            if len(buf) < total:
                break   # need more bytes for the rest of the frame

            body = bytes(buf[2:HEADER_LEN + length])
            (rx_crc,) = struct.unpack(">H", bytes(buf[HEADER_LEN + length:total]))
            if rx_crc != crc16_ccitt(body):
                self.crc_errors += 1
                del buf[:1]
                continue

            frames.append(Frame(flags=body[0], type=body[2], seq=body[3], payload=body[4:]))
            del buf[:total]

        return frames


# ---- Command builders -------------------------------------------------------------------------

def cmd_ping(seq: int) -> bytes:
    return build_frame(MsgType.COMMAND, seq, bytes([Cmd.PING]))


def cmd_status_req(seq: int) -> bytes:
    return build_frame(MsgType.COMMAND, seq, bytes([Cmd.STATUS_REQ]))


def cmd_set_setting(seq: int, setting_id: int, value: int) -> bytes:
    return build_frame(MsgType.COMMAND, seq,
                       bytes([Cmd.SET_SETTING]) + struct.pack(">BH", setting_id, value))


def cmd_stream_ctrl(seq: int, enable: bool, period_ms: int = MIN_STREAM_PERIOD_MS) -> bytes:
    return build_frame(MsgType.COMMAND, seq,
                       bytes([Cmd.STREAM_CTRL]) + struct.pack(">BH", 1 if enable else 0, period_ms))


# ---- Decoders ---------------------------------------------------------------------------------

def parse_response(frame: Frame) -> Tuple[int, int, bytes]:
    """Return (cmd_id, status, data) from a RESPONSE frame."""
    if frame.type != MsgType.RESPONSE or len(frame.payload) < 2:
        raise ValueError("not a valid RESPONSE frame")
    return frame.payload[0], frame.payload[1], frame.payload[2:]


def parse_status_block(data: bytes) -> dict:
    if len(data) < STATUS_BLOCK_LEN:
        raise ValueError("status block too short")
    uptime_s, state, error_flags = struct.unpack(STATUS_BLOCK_FMT, data[:STATUS_BLOCK_LEN])
    return {"uptime_s": uptime_s, "state": state, "error_flags": error_flags}


def cmd_can_fwd(seq: int, enable: bool, op_min: int = 0, op_max: int = 0xFFF) -> bytes:
    return build_frame(MsgType.COMMAND, seq,
                       bytes([Cmd.CAN_FWD]) + struct.pack(">BHH", 1 if enable else 0, op_min, op_max))


def cmd_tlm_ctrl(seq: int, tlm_id: int, period_ms: int) -> bytes:
    return build_frame(MsgType.COMMAND, seq,
                       bytes([Cmd.TLM_CTRL]) + struct.pack(">BH", tlm_id, period_ms))


def build_can_tlm(src: int, op: int, ts_ms: int, data: bytes) -> bytes:
    """CAN_FRAME telemetry payload (with tlm_id), matching pkt_can_tlm_pack() in C."""
    return bytes([Tlm.CAN_FRAME, src]) + struct.pack(">HI", op, ts_ms) + data[:CAN_TLM_MAX_DATA]


def parse_can_block(block: bytes) -> dict:
    """Parse a CAN_FRAME block WITHOUT its tlm_id byte: [src, op(2), ts_ms(4), data...]."""
    if len(block) < CAN_TLM_HDR_LEN - 1:
        raise ValueError("CAN frame block too short")
    src, op, ts_ms = struct.unpack(">BHI", block[:7])
    return {"src": src, "op": op, "ts_ms": ts_ms, "data": bytes(block[7:])}
