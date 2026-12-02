"""Unit tests for packet_proto. Run: python -m unittest (from tools/arduino)."""

import unittest

import packet_proto as pp

# Golden vectors (big-endian). The C implementation on CDH should reproduce these exactly.
VEC_PING = bytes.fromhex("a5 5a 00 01 01 01 01 73 98")
VEC_STATUS_REQ = bytes.fromhex("a5 5a 00 01 01 02 02 16 a8")
VEC_SET_SETTING = bytes.fromhex("a5 5a 00 04 01 03 03 03 01 f4 05 ac")
VEC_PING_RESP = bytes.fromhex("a5 5a 00 02 02 01 01 00 a3 fa")


class TestCrc(unittest.TestCase):
    def test_check_value(self):
        self.assertEqual(pp.crc16_ccitt(b"123456789"), 0x29B1)

    def test_empty(self):
        self.assertEqual(pp.crc16_ccitt(b""), 0xFFFF)


class TestBuild(unittest.TestCase):
    def test_golden_vectors(self):
        self.assertEqual(pp.cmd_ping(1), VEC_PING)
        self.assertEqual(pp.cmd_status_req(2), VEC_STATUS_REQ)
        self.assertEqual(pp.cmd_set_setting(3, 3, 500), VEC_SET_SETTING)
        self.assertEqual(pp.build_frame(pp.MsgType.RESPONSE, 1, bytes([1, 0])), VEC_PING_RESP)

    def test_max_payload_ok(self):
        frame = pp.build_frame(pp.MsgType.COMMAND, 0, bytes(pp.MAX_PAYLOAD))
        self.assertEqual(len(frame), pp.HEADER_LEN + pp.MAX_PAYLOAD + pp.CRC_LEN)

    def test_oversize_rejected(self):
        with self.assertRaises(ValueError):
            pp.build_frame(pp.MsgType.COMMAND, 0, bytes(pp.MAX_PAYLOAD + 1))

    def test_seq_wraps(self):
        frame = pp.build_frame(pp.MsgType.COMMAND, 256 + 7, b"\x01")
        self.assertEqual(frame[5], 7)


class TestParser(unittest.TestCase):
    def test_single_frame(self):
        frames = pp.FrameParser().feed(VEC_PING)
        self.assertEqual(len(frames), 1)
        f = frames[0]
        self.assertEqual((f.type, f.seq, f.payload), (pp.MsgType.COMMAND, 1, b"\x01"))

    def test_one_byte_at_a_time(self):
        parser = pp.FrameParser()
        frames = []
        for b in VEC_SET_SETTING:
            frames += parser.feed(bytes([b]))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].payload, bytes([0x03, 0x03, 0x01, 0xF4]))

    def test_split_across_chunks(self):
        parser = pp.FrameParser()
        self.assertEqual(parser.feed(VEC_PING[:4]), [])
        frames = parser.feed(VEC_PING[4:])
        self.assertEqual(len(frames), 1)

    def test_two_frames_one_chunk(self):
        frames = pp.FrameParser().feed(VEC_PING + VEC_STATUS_REQ)
        self.assertEqual([f.seq for f in frames], [1, 2])

    def test_leading_garbage(self):
        parser = pp.FrameParser()
        frames = parser.feed(b"\x00\xff\x13" + VEC_PING)
        self.assertEqual(len(frames), 1)
        self.assertEqual(parser.resyncs, 3)

    def test_sync_bytes_inside_payload(self):
        payload = bytes([0x01, 0xA5, 0x5A, 0xA5, 0x5A])
        wire = pp.build_frame(pp.MsgType.COMMAND, 9, payload)
        frames = pp.FrameParser().feed(wire)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].payload, payload)

    def test_bad_crc_then_valid_frame(self):
        bad = bytearray(VEC_PING)
        bad[-1] ^= 0xFF
        parser = pp.FrameParser()
        frames = parser.feed(bytes(bad) + VEC_STATUS_REQ)
        self.assertEqual([f.seq for f in frames], [2])
        self.assertEqual(parser.crc_errors, 1)

    def test_oversize_length_rejected(self):
        bogus = pp.SYNC + bytes([0x00, pp.MAX_PAYLOAD + 1, 0x01, 0x01])
        parser = pp.FrameParser()
        frames = parser.feed(bogus + VEC_PING)
        self.assertEqual(len(frames), 1)
        self.assertEqual(parser.length_errors, 1)

    def test_truncated_frame_waits(self):
        parser = pp.FrameParser()
        self.assertEqual(parser.feed(VEC_SET_SETTING[:-1]), [])
        self.assertEqual(len(parser.feed(VEC_SET_SETTING[-1:])), 1)

    def test_half_sync_at_chunk_end_kept(self):
        parser = pp.FrameParser()
        self.assertEqual(parser.feed(b"\x00\xA5"), [])
        frames = parser.feed(VEC_PING[1:])
        self.assertEqual(len(frames), 1)


class TestDecoders(unittest.TestCase):
    def test_parse_response(self):
        frame = pp.FrameParser().feed(VEC_PING_RESP)[0]
        self.assertEqual(pp.parse_response(frame), (pp.Cmd.PING, pp.Status.OK, b""))

    def test_parse_response_rejects_command_frame(self):
        frame = pp.FrameParser().feed(VEC_PING)[0]
        with self.assertRaises(ValueError):
            pp.parse_response(frame)

    def test_status_block(self):
        data = bytes([0, 0, 1, 0, 2, 0x80])
        self.assertEqual(pp.parse_status_block(data),
                         {"uptime_s": 256, "state": 2, "error_flags": 0x80})

    def test_stream_ctrl_encoding(self):
        frame = pp.FrameParser().feed(pp.cmd_stream_ctrl(4, True, 250))[0]
        self.assertEqual(frame.payload, bytes([pp.Cmd.STREAM_CTRL, 1, 0, 250]))


class TestBridgeSketch(unittest.TestCase):
    def test_stream_off_frame_matches_protocol(self):
        """The frame hardcoded in cdh_bridge.ino must equal what packet_proto generates."""
        import os
        import re
        path = os.path.join(os.path.dirname(__file__), "cdh_bridge", "cdh_bridge.ino")
        with open(path) as f:
            src = f.read()
        m = re.search(r"STREAM_OFF_FRAME\[\]\s*=\s*\{([^}]*)\}", src)
        self.assertIsNotNone(m, "STREAM_OFF_FRAME not found in cdh_bridge.ino")
        sketch_bytes = bytes(int(tok, 16) for tok in re.findall(r"0x[0-9A-Fa-f]{2}", m.group(1)))
        self.assertEqual(sketch_bytes, pp.cmd_stream_ctrl(0, False, 100))


if __name__ == "__main__":
    unittest.main()
