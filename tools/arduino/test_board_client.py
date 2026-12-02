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
