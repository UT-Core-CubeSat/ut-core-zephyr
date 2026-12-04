"""Tests for ops.py, telemetry.py and board_log.Recorder. No hardware needed."""

import csv
import io
import json
import struct
import unittest

import ops
import packet_proto as pp
import telemetry
from board_log import Recorder, _parse_tlm_spec


def tlm_frame(payload: bytes) -> pp.Frame:
    return pp.Frame(flags=0, type=pp.MsgType.TELEMETRY, seq=0, payload=payload)


class TestOps(unittest.TestCase):
    def test_known_opcodes_come_from_ops_h(self):
        self.assertEqual(ops.OP_SOH_CORE, 0x410)
        self.assertEqual(ops.name_of(0x301), "OP_GNSS_POS")

    def test_response_opcodes_apply_offset(self):
        self.assertEqual(ops.VALUE_BY_NAME["OP_RESP_GET_POS"], ops.OP_GET_POS + 0x100)

    def test_unknown_opcode_has_readable_name(self):
        self.assertEqual(ops.name_of(0xABC), "OP_0xABC")


class TestWireFormat(unittest.TestCase):
    def test_can_tlm_matches_c_golden(self):
        # Same vector as test_can_tlm_pack in apps/CDH/UART/tests/test_packet_link.c.
        got = pp.build_can_tlm(6, 0x301, 0x01020304, bytes([0xAA, 0xBB, 0xCC]))
        self.assertEqual(got, bytes([0x10, 0x06, 0x03, 0x01, 0x01, 0x02, 0x03, 0x04,
                                     0xAA, 0xBB, 0xCC]))

    def test_can_tlm_truncates_like_c(self):
        got = pp.build_can_tlm(1, 2, 3, bytes(64))
        self.assertEqual(len(got), pp.MAX_PAYLOAD)

    def test_parse_can_block_roundtrip(self):
        block = pp.build_can_tlm(6, 0x301, 99, b"\x01\x02")[1:]
        self.assertEqual(pp.parse_can_block(block),
                         {"src": 6, "op": 0x301, "ts_ms": 99, "data": b"\x01\x02"})


class TestDecoders(unittest.TestCase):
    def test_soh_core(self):
        rec = telemetry.decode_can(2, ops.OP_SOH_CORE, 1234,
                                   struct.pack(">IHbB", 77, 3300, 25, 0x13))
        self.assertEqual(rec["name"], "OP_SOH_CORE")
        self.assertEqual((rec["uptime_s"], rec["vdd_mv"], rec["temp_c"]), (77, 3300, 25))
        self.assertEqual((rec["schema_version"], rec["reset_cause"]), (1, "watchdog"))

    def test_soh_core_sentinels_become_none(self):
        rec = telemetry.decode_can(2, ops.OP_SOH_CORE, 0, struct.pack(">IHbB", 1, 0xFFFF, -128, 0x11))
        self.assertIsNone(rec["vdd_mv"])
        self.assertIsNone(rec["temp_c"])

    def test_gnss_pos(self):
        rec = telemetry.decode_can(6, ops.OP_GNSS_POS, 0,
                                   struct.pack(">iii", 405000000, -1119000000, 142000))
        self.assertAlmostEqual(rec["lat_deg"], 40.5)
        self.assertAlmostEqual(rec["lon_deg"], -111.9)
        self.assertAlmostEqual(rec["alt_m"], 1420.0)

    def test_unknown_opcode_keeps_raw_bytes(self):
        rec = telemetry.decode_can(3, 0xABC, 5, b"\xDE\xAD")
        self.assertEqual(rec["raw"], "dead")
        self.assertNotIn("decode_error", rec)

    def test_short_payload_is_reported_not_raised(self):
        rec = telemetry.decode_can(2, ops.OP_SOH_CORE, 0, b"\x00\x01")
        self.assertIn("decode_error", rec)
        self.assertEqual(rec["raw"], "0001")

    def test_status_local(self):
        rec = telemetry.decode_local(pp.Tlm.STATUS, struct.pack(pp.STATUS_BLOCK_FMT, 10, 2, 1))
        self.assertEqual((rec["mode"], rec["fault"], rec["uptime_s"]), ("DOWNLINK", "boot_failed", 10))

    def test_settings_signed(self):
        rec = telemetry.decode_local(pp.Tlm.SETTINGS, struct.pack(">hhH", -40, 85, 20))
        self.assertEqual((rec["temp_safe_min_c"], rec["temp_safe_max_c"]), (-40, 85))

    def test_link_stats(self):
        rec = telemetry.decode_local(pp.Tlm.LINK_STATS, struct.pack(">IIII", 5, 1, 2, 3))
        self.assertEqual(rec["can_forwarded"], 5)
        self.assertEqual(rec["frame_crc_errors"], 3)

    def test_decode_frame_dispatches(self):
        can = tlm_frame(pp.build_can_tlm(6, ops.OP_GNSS_POS, 7, struct.pack(">iii", 0, 0, 0)))
        self.assertEqual(telemetry.decode_frame(can)["name"], "OP_GNSS_POS")
        loc = tlm_frame(bytes([pp.Tlm.STATUS]) + struct.pack(pp.STATUS_BLOCK_FMT, 1, 0, 0))
        self.assertEqual(telemetry.decode_frame(loc)["name"], "status")
        resp = pp.Frame(flags=0, type=pp.MsgType.RESPONSE, seq=0, payload=b"\x01\x00")
        self.assertIsNone(telemetry.decode_frame(resp))

    def test_new_decoder_is_one_function(self):
        @telemetry.can_decoder(0xFF0)
        def _demo(data):
            return {"x": data[0]}
        try:
            self.assertEqual(telemetry.decode_can(1, 0xFF0, 0, b"\x07")["x"], 7)
        finally:
            del telemetry.CAN_DECODERS[0xFF0]


class TestRecorder(unittest.TestCase):
    def test_writes_jsonl_and_long_csv_and_series(self):
        jsonl, out = io.StringIO(), io.StringIO()
        rec = Recorder(jsonl, csv.writer(out), echo=False)
        rec.handle(tlm_frame(pp.build_can_tlm(2, ops.OP_SOH_CORE, 50,
                                              struct.pack(">IHbB", 9, 3300, 21, 0x11))))
        row = json.loads(jsonl.getvalue().splitlines()[0])
        self.assertEqual((row["name"], row["temp_c"], row["src"]), ("OP_SOH_CORE", 21, 2))
        csv_rows = list(csv.reader(io.StringIO(out.getvalue())))
        self.assertIn(["OP_SOH_CORE", "2", "50", "temp_c", "21"], [r[1:] for r in csv_rows])
        self.assertEqual(rec.snapshot("OP_SOH_CORE.temp_c")[0][1], 21)
        self.assertEqual(rec.snapshot("nothing.here"), [])

    def test_ignores_non_telemetry(self):
        rec = Recorder(io.StringIO(), None, echo=False)
        rec.handle(pp.Frame(flags=0, type=pp.MsgType.RESPONSE, seq=0, payload=b"\x01\x00"))
        self.assertEqual(rec.count, 0)

    def test_tlm_spec_parsing(self):
        self.assertEqual(_parse_tlm_spec("status:1000"), (pp.Tlm.STATUS, 1000))
        self.assertEqual(_parse_tlm_spec("0x20:500"), (0x20, 500))
        with self.assertRaises(Exception):
            _parse_tlm_spec("nonsense:10")


if __name__ == "__main__":
    unittest.main()
