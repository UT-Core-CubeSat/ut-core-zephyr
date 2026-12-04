"""TCP client for the ESP32 bridge: sends framed commands, matches responses, collects telemetry.

Library use:
    with BoardClient("192.168.4.1", 5000) as board:
        board.ping()
        print(board.status())

CLI (bench testing):
    python board_client.py ping
    python board_client.py status
    python board_client.py set 3 500
    python board_client.py stream on 250
    python board_client.py led 2 on
    python board_client.py can on 0x300 0x4FF      # forward CAN opcodes 0x300..0x4FF
    python board_client.py getcan 0x410            # latest cached frame for an opcode
    python board_client.py listen 10
"""

import argparse
import queue
import socket
import struct
import threading
import time
from typing import Callable, Dict, Optional

import packet_proto as pp

DEFAULT_HOST = "192.168.4.1"
DEFAULT_PORT = 5000
DEFAULT_TIMEOUT_S = 2.0


class CommandError(Exception):
    """The board answered with a non-OK status."""

    def __init__(self, cmd_id: int, status: int):
        super().__init__(f"command 0x{cmd_id:02X} failed: {_status_name(status)}")
        self.cmd_id = cmd_id
        self.status = status


def _status_name(status: int) -> str:
    try:
        return pp.Status(status).name
    except ValueError:
        return f"0x{status:02X}"


class BoardClient:
    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT,
                 timeout: float = DEFAULT_TIMEOUT_S,
                 on_telemetry: Optional[Callable[[pp.Frame], None]] = None):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.on_telemetry = on_telemetry
        self.telemetry: "queue.Queue[pp.Frame]" = queue.Queue()
        self.parser = pp.FrameParser()

        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._seq = 0
        self._lock = threading.Lock()
        self._pending: Dict[int, "queue.Queue[pp.Frame]"] = {}

    # ---- connection ---------------------------------------------------------------------------

    def connect(self) -> None:
        self._sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self._sock.settimeout(0.2)   # short timeout so the reader can notice close()
        self._running = True
        self._thread = threading.Thread(target=self._reader, name="board-reader", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._running = False
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._sock = None
        self._thread = None

    def __enter__(self) -> "BoardClient":
        self.connect()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def _reader(self) -> None:
        sock = self._sock
        while self._running and sock is not None:
            try:
                data = sock.recv(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:   # peer closed
                break
            for frame in self.parser.feed(data):
                self._dispatch(frame)
        self._running = False

    def _dispatch(self, frame: pp.Frame) -> None:
        if frame.type == pp.MsgType.RESPONSE:
            with self._lock:
                waiter = self._pending.get(frame.seq)
            if waiter is not None:
                waiter.put(frame)
        elif frame.type == pp.MsgType.TELEMETRY:
            self.telemetry.put(frame)
            if self.on_telemetry is not None:
                self.on_telemetry(frame)

    # ---- commands -----------------------------------------------------------------------------

    def _next_seq(self) -> int:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFF
            return self._seq

    def send_command(self, payload: bytes, timeout: Optional[float] = None) -> pp.Frame:
        """Send a COMMAND and wait for the RESPONSE with the same Seq."""
        if self._sock is None or not self._running:
            raise ConnectionError("not connected")
        seq = self._next_seq()
        waiter: "queue.Queue[pp.Frame]" = queue.Queue(maxsize=1)
        with self._lock:
            self._pending[seq] = waiter   # register before sending to avoid a race
        try:
            self._sock.sendall(pp.build_frame(pp.MsgType.COMMAND, seq, payload))
            try:
                return waiter.get(timeout=timeout if timeout is not None else self.timeout)
            except queue.Empty:
                raise TimeoutError(f"no response to command 0x{payload[0]:02X} (seq {seq})")
        finally:
            with self._lock:
                self._pending.pop(seq, None)

    def _checked(self, payload: bytes) -> bytes:
        cmd_id, status, data = pp.parse_response(self.send_command(payload))
        if status != pp.Status.OK:
            raise CommandError(cmd_id, status)
        return data

    def ping(self) -> float:
        """Round-trip time in milliseconds."""
        start = time.monotonic()
        self._checked(bytes([pp.Cmd.PING]))
        return (time.monotonic() - start) * 1000.0

    def status(self) -> dict:
        return pp.parse_status_block(self._checked(bytes([pp.Cmd.STATUS_REQ])))

    def set_setting(self, setting_id: int, value: int) -> int:
        data = self._checked(bytes([pp.Cmd.SET_SETTING]) + struct.pack(">BH", setting_id, value))
        return struct.unpack(">H", data[:2])[0] if len(data) >= 2 else value

    def stream(self, enable: bool, period_ms: int = pp.MIN_STREAM_PERIOD_MS) -> None:
        if enable and period_ms < pp.MIN_STREAM_PERIOD_MS:
            raise ValueError(f"period_ms must be >= {pp.MIN_STREAM_PERIOD_MS}")
        self._checked(bytes([pp.Cmd.STREAM_CTRL]) + struct.pack(">BH", 1 if enable else 0, period_ms))

    def can_forward(self, enable: bool, op_min: int = 0, op_max: int = 0xFFF) -> None:
        """Forward received CAN frames with opcode in [op_min, op_max] as CAN_FRAME telemetry."""
        self._checked(bytes([pp.Cmd.CAN_FWD]) + struct.pack(">BHH", 1 if enable else 0,
                                                             op_min, op_max))

    def tlm_stream(self, tlm_id: int, period_ms: int) -> None:
        """Stream a CDH-local telemetry item every period_ms (0 stops it)."""
        if period_ms != 0 and period_ms < pp.MIN_TLM_PERIOD_MS:
            raise ValueError(f"period_ms must be 0 or >= {pp.MIN_TLM_PERIOD_MS}")
        self._checked(bytes([pp.Cmd.TLM_CTRL]) + struct.pack(">BH", tlm_id, period_ms))

    def get_tlm(self, tlm_id: int) -> dict:
        """One-shot read of a CDH-local item, decoded."""
        import telemetry
        data = self._checked(bytes([pp.Cmd.GET_TLM, tlm_id]))
        return telemetry.decode_local(tlm_id, data)

    def get_can(self, op: int, src: int = 0xFF) -> dict:
        """Latest CAN frame CDH has seen for an opcode (src 0xFF = any), decoded."""
        import telemetry
        data = self._checked(bytes([pp.Cmd.GET_CAN]) + struct.pack(">BH", src, op))
        c = pp.parse_can_block(data)
        return telemetry.decode_can(c["src"], c["op"], c["ts_ms"], c["data"])

    def all_streams_off(self) -> None:
        """Stop every stream: status, local items and CAN forwarding."""
        self.stream(False)

    def set_led(self, led: int, on: bool) -> None:
        """Turn led0..led2 on or off."""
        self._checked(bytes([pp.Cmd.SET_LED, led, 1 if on else 0]))


# ---- CLI --------------------------------------------------------------------------------------

def _print_telemetry(frame: pp.Frame) -> None:
    import telemetry
    rec = telemetry.decode_frame(frame)
    if rec is None:
        print("telemetry (raw):", frame.payload.hex(" "))
    else:
        print("telemetry:", rec)


def main() -> None:
    ap = argparse.ArgumentParser(description="Bench client for the CDH packet link")
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ping")
    sub.add_parser("status")
    p_set = sub.add_parser("set")
    p_set.add_argument("setting_id", type=int)
    p_set.add_argument("value", type=int)
    p_stream = sub.add_parser("stream")
    p_stream.add_argument("state", choices=["on", "off"])
    p_stream.add_argument("period_ms", type=int, nargs="?", default=pp.MIN_STREAM_PERIOD_MS)
    p_led = sub.add_parser("led")
    p_led.add_argument("led", type=int, choices=[0, 1, 2])
    p_led.add_argument("state", choices=["on", "off"])
    p_can = sub.add_parser("can")
    p_can.add_argument("state", choices=["on", "off"])
    p_can.add_argument("op_min", type=lambda x: int(x, 0), nargs="?", default=0)
    p_can.add_argument("op_max", type=lambda x: int(x, 0), nargs="?", default=0xFFF)
    p_tlm = sub.add_parser("tlm")
    p_tlm.add_argument("tlm_id", type=lambda x: int(x, 0))
    p_tlm.add_argument("period_ms", type=int)
    p_get = sub.add_parser("get")
    p_get.add_argument("tlm_id", type=lambda x: int(x, 0))
    p_getcan = sub.add_parser("getcan")
    p_getcan.add_argument("op", type=lambda x: int(x, 0))
    p_getcan.add_argument("src", type=lambda x: int(x, 0), nargs="?", default=0xFF)
    p_listen = sub.add_parser("listen")
    p_listen.add_argument("seconds", type=float, nargs="?", default=10.0)
    args = ap.parse_args()

    with BoardClient(args.host, args.port, on_telemetry=_print_telemetry) as board:
        if args.cmd == "ping":
            print(f"ping ok, {board.ping():.1f} ms")
        elif args.cmd == "status":
            print(board.status())
        elif args.cmd == "set":
            print("value now", board.set_setting(args.setting_id, args.value))
        elif args.cmd == "stream":
            board.stream(args.state == "on", args.period_ms)
            print(f"stream {args.state}")
        elif args.cmd == "led":
            board.set_led(args.led, args.state == "on")
            print(f"led{args.led} {args.state}")
        elif args.cmd == "can":
            board.can_forward(args.state == "on", args.op_min, args.op_max)
            print(f"CAN forwarding {args.state}")
        elif args.cmd == "tlm":
            board.tlm_stream(args.tlm_id, args.period_ms)
            print(f"tlm 0x{args.tlm_id:02X} period {args.period_ms} ms")
        elif args.cmd == "get":
            print(board.get_tlm(args.tlm_id))
        elif args.cmd == "getcan":
            print(board.get_can(args.op, args.src))
        elif args.cmd == "listen":
            time.sleep(args.seconds)
        print(f"(crc errors: {board.parser.crc_errors}, length errors: {board.parser.length_errors})")


if __name__ == "__main__":
    main()
