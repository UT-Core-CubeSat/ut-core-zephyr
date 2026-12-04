"""Loopback tests for BoardClient using an in-process fake CDH server (no hardware)."""

import socket
import struct
import threading
import unittest

import packet_proto as pp
from board_client import BoardClient, CommandError


class FakeCdh:
    """Minimal CDH stand-in: answers commands, optionally pushes telemetry."""

    def __init__(self, silent_cmds=()):
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.silent_cmds = set(silent_cmds)
        self.settings = {}
        self.leds = {}
        self.can_fwd = None
        self.tlm_periods = {}
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        conn, _ = self.srv.accept()
        conn.settimeout(2.0)
        parser = pp.FrameParser()
        tlm_seq = 0
        try:
            while True:
                data = conn.recv(256)
                if not data:
                    return
                for f in parser.feed(data):
                    cmd = f.payload[0]
                    if cmd in self.silent_cmds:
                        continue
                    status, extra = pp.Status.OK, b""
                    if cmd == pp.Cmd.STATUS_REQ:
                        extra = struct.pack(pp.STATUS_BLOCK_FMT, 1234, 2, 0)
                    elif cmd == pp.Cmd.SET_SETTING:
                        sid, val = struct.unpack(">BH", f.payload[1:4])
                        if sid > 10:
                            status = pp.Status.BAD_SETTING
                        else:
                            self.settings[sid] = val
                            extra = struct.pack(">H", val)
                    elif cmd == pp.Cmd.CAN_FWD:
                        en, lo, hi = struct.unpack(">BHH", f.payload[1:6])
                        if en and (lo > hi or hi > 0xFFF):
                            status = pp.Status.BAD_ARGS
                        else:
                            self.can_fwd = (en, lo, hi)
                    elif cmd == pp.Cmd.TLM_CTRL:
                        tid, period = struct.unpack(">BH", f.payload[1:4])
                        if tid not in (pp.Tlm.STATUS, pp.Tlm.SETTINGS, pp.Tlm.LINK_STATS):
                            status = pp.Status.BAD_ARGS
                        else:
                            self.tlm_periods[tid] = period
                    elif cmd == pp.Cmd.GET_TLM:
                        if f.payload[1] == pp.Tlm.SETTINGS:
                            extra = struct.pack(">hhH", -40, 85, 20)
                        else:
                            status = pp.Status.BAD_ARGS
                    elif cmd == pp.Cmd.GET_CAN:
                        src, op = struct.unpack(">BH", f.payload[1:4])
                        if op == 0x410:
                            extra = pp.build_can_tlm(2, op, 5, struct.pack(">IHbB", 9, 3300, 21, 0x11))[1:]
                        else:
                            status = pp.Status.NOT_FOUND
                    elif cmd == pp.Cmd.SET_LED:
                        led, state = f.payload[1], f.payload[2]
                        if led > 2 or state > 1:
                            status = pp.Status.BAD_ARGS
                        else:
                            self.leds[led] = state
                            extra = bytes([led, state])
                    elif cmd == pp.Cmd.STREAM_CTRL:
                        tlm_payload = bytes([pp.Tlm.STATUS]) + struct.pack(pp.STATUS_BLOCK_FMT, 99, 1, 0)
                        tlm_seq += 1
                        # Telemetry is sent before the response to prove routing is by Type/Seq.
                        conn.sendall(pp.build_frame(pp.MsgType.TELEMETRY, tlm_seq, tlm_payload))
                    resp = bytes([cmd, status]) + extra
                    # Deliver in two chunks to exercise stream reassembly.
                    wire = pp.build_frame(pp.MsgType.RESPONSE, f.seq, resp)
                    conn.sendall(wire[:3])
                    conn.sendall(wire[3:])
        except OSError:
            pass
        finally:
            conn.close()
            self.srv.close()


class TestBoardClient(unittest.TestCase):
    def test_ping_status_set(self):
        fake = FakeCdh()
        with BoardClient("127.0.0.1", fake.port, timeout=2.0) as board:
            self.assertGreaterEqual(board.ping(), 0.0)
            self.assertEqual(board.status(), {"uptime_s": 1234, "state": 2, "error_flags": 0})
            self.assertEqual(board.set_setting(3, 500), 500)
            self.assertEqual(fake.settings[3], 500)

    def test_set_led(self):
        fake = FakeCdh()
        with BoardClient("127.0.0.1", fake.port) as board:
            board.set_led(2, True)
            self.assertEqual(fake.leds[2], 1)
            board.set_led(2, False)
            self.assertEqual(fake.leds[2], 0)
            with self.assertRaises(CommandError):
                board.set_led(3, True)

    def test_can_forward_and_tlm_stream(self):
        fake = FakeCdh()
        with BoardClient("127.0.0.1", fake.port) as board:
            board.can_forward(True, 0x300, 0x4FF)
            self.assertEqual(fake.can_fwd, (1, 0x300, 0x4FF))
            board.tlm_stream(pp.Tlm.SETTINGS, 500)
            self.assertEqual(fake.tlm_periods[pp.Tlm.SETTINGS], 500)
            with self.assertRaises(CommandError):
                board.can_forward(True, 0x500, 0x300)   # min > max
            with self.assertRaises(ValueError):
                board.tlm_stream(pp.Tlm.STATUS, 50)      # below the minimum period

    def test_get_tlm_and_get_can_are_decoded(self):
        fake = FakeCdh()
        with BoardClient("127.0.0.1", fake.port) as board:
            self.assertEqual(board.get_tlm(pp.Tlm.SETTINGS)["temp_safe_min_c"], -40)
            rec = board.get_can(0x410)
            self.assertEqual((rec["name"], rec["temp_c"], rec["src"]), ("OP_SOH_CORE", 21, 2))
            with self.assertRaises(CommandError) as ctx:
                board.get_can(0x123)
            self.assertEqual(ctx.exception.status, pp.Status.NOT_FOUND)

    def test_error_status_raises(self):
        fake = FakeCdh()
        with BoardClient("127.0.0.1", fake.port) as board:
            with self.assertRaises(CommandError) as ctx:
                board.set_setting(99, 1)
            self.assertEqual(ctx.exception.status, pp.Status.BAD_SETTING)

    def test_timeout_when_no_response(self):
        fake = FakeCdh(silent_cmds=[pp.Cmd.PING])
        with BoardClient("127.0.0.1", fake.port, timeout=0.3) as board:
            with self.assertRaises(TimeoutError):
                board.ping()

    def test_telemetry_routed_separately(self):
        fake = FakeCdh()
        got = []
        with BoardClient("127.0.0.1", fake.port, on_telemetry=got.append) as board:
            board.stream(True, 250)
            frame = board.telemetry.get(timeout=2.0)
            self.assertEqual(frame.type, pp.MsgType.TELEMETRY)
            self.assertEqual(pp.parse_status_block(frame.payload[1:]),
                             {"uptime_s": 99, "state": 1, "error_flags": 0})
            self.assertEqual(len(got), 1)

    def test_stream_period_floor(self):
        fake = FakeCdh()
        with BoardClient("127.0.0.1", fake.port) as board:
            with self.assertRaises(ValueError):
                board.stream(True, pp.MIN_STREAM_PERIOD_MS - 1)

    def test_not_connected(self):
        with self.assertRaises(ConnectionError):
            BoardClient().ping()


if __name__ == "__main__":
    unittest.main()
