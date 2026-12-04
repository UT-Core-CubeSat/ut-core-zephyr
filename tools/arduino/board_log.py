"""Log and (optionally) live-plot everything CDH streams.

    python board_log.py                              # forward all CAN + status/link stats, log to a file
    python board_log.py --can 0x300 0x4FF            # only forward opcodes 0x300..0x4FF
    python board_log.py --tlm status:1000 settings:5000
    python board_log.py --seconds 600 --out run1.jsonl --csv run1.csv
    python board_log.py --plot OP_SOH_CORE.temp_c --plot OP_GNSS_POS.alt_m     # needs matplotlib

Every record is one JSON object per line (JSONL) with a laptop timestamp `t` (seconds since the
epoch) added to the decoded fields, for example:

    {"t": 1767312000.1, "kind": "can", "name": "OP_SOH_CORE", "op": 1040, "src": 2, "cdh_ms": 91234,
     "uptime_s": 91, "vdd_mv": 3300, "temp_c": 25, ...}

--csv additionally writes a long-format CSV (t, name, src, cdh_ms, field, value), one row per
numeric field, which loads straight into pandas or a spreadsheet pivot table.

On exit (Ctrl+C or --seconds) every stream on the board is switched off.
Standard library only, except --plot which needs matplotlib.
"""

import argparse
import collections
import csv
import json
import threading
import time
from typing import Deque, Dict, List, Optional, Tuple

import packet_proto as pp
import telemetry
from board_client import DEFAULT_HOST, DEFAULT_PORT, BoardClient

PLOT_POINTS = 600          # samples kept per plotted series
DEFAULT_TLM = ["status:1000", "link_stats:5000"]


def _int(x: str) -> int:
    return int(x, 0)


class Recorder:
    """Turns TELEMETRY frames into records; writes them out and keeps plot series.

    Thread-safe: board_client calls handle() from its reader thread while a plot may read series.
    """

    def __init__(self, jsonl, csv_writer=None, echo: bool = True):
        self._jsonl = jsonl
        self._csv = csv_writer
        self._echo = echo
        self._lock = threading.Lock()
        self.series: Dict[str, Deque[Tuple[float, float]]] = {}
        self.count = 0

    def handle(self, frame: pp.Frame) -> None:
        rec = telemetry.decode_frame(frame)
        if rec is None:
            return
        t = time.time()
        rec = {"t": round(t, 3), **rec}
        with self._lock:
            self.count += 1
            if self._jsonl is not None:
                self._jsonl.write(json.dumps(rec) + "\n")
                self._jsonl.flush()
            for field, value in rec.items():
                if field in ("t", "kind", "name", "op", "src", "cdh_ms", "tlm_id"):
                    continue
                if isinstance(value, bool) or not isinstance(value, (int, float)):
                    continue
                if self._csv is not None:
                    self._csv.writerow([rec["t"], rec["name"], rec.get("src", ""),
                                        rec.get("cdh_ms", ""), field, value])
                key = f"{rec['name']}.{field}"
                self.series.setdefault(key, collections.deque(maxlen=PLOT_POINTS)).append((t, value))
        if self._echo:
            print(rec)

    def snapshot(self, key: str) -> List[Tuple[float, float]]:
        with self._lock:
            return list(self.series.get(key, ()))


def _parse_tlm_spec(spec: str) -> Tuple[int, int]:
    """'status:1000' or '0x20:5000' -> (tlm_id, period_ms)."""
    name, _, period = spec.partition(":")
    if not period:
        raise argparse.ArgumentTypeError(f"{spec!r}: expected NAME:PERIOD_MS")
    try:
        tlm_id = int(name, 0)
    except ValueError:
        try:
            tlm_id = int(pp.Tlm[name.upper()])
        except KeyError:
            raise argparse.ArgumentTypeError(f"{name!r} is not a known telemetry item")
    return tlm_id, int(period)


def _run_plot(rec: Recorder, keys: List[str], seconds: Optional[float]) -> None:
    try:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
    except ImportError:
        raise SystemExit("--plot needs matplotlib:  pip install matplotlib")

    fig, axes = plt.subplots(len(keys), 1, sharex=True, squeeze=False)
    lines = {}
    for ax, key in zip(axes[:, 0], keys):
        (lines[key],) = ax.plot([], [])
        ax.set_ylabel(key, fontsize=8)
        ax.grid(True)
    axes[-1, 0].set_xlabel("seconds ago")

    def update(_):
        now = time.time()
        for ax, key in zip(axes[:, 0], keys):
            pts = rec.snapshot(key)
            if pts:
                lines[key].set_data([p[0] - now for p in pts], [p[1] for p in pts])
                ax.relim()
                ax.autoscale_view()
        return list(lines.values())

    _anim = FuncAnimation(fig, update, interval=500, cache_frame_data=False)
    if seconds is not None:
        threading.Timer(seconds, lambda: plt.close(fig)).start()
    plt.show()


def main() -> None:
    ap = argparse.ArgumentParser(description="Log and plot CDH telemetry")
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--can", type=_int, nargs=2, metavar=("OP_MIN", "OP_MAX"), default=[0, 0xFFF],
                    help="forward CAN opcodes in this range (default: all)")
    ap.add_argument("--no-can", action="store_true", help="do not forward CAN frames")
    ap.add_argument("--tlm", type=_parse_tlm_spec, nargs="*", metavar="NAME:MS",
                    default=[_parse_tlm_spec(s) for s in DEFAULT_TLM],
                    help="CDH-local items to stream (default: %s)" % " ".join(DEFAULT_TLM))
    ap.add_argument("--out", default=time.strftime("cdh_log_%Y%m%d_%H%M%S.jsonl"))
    ap.add_argument("--csv", help="also write a long-format CSV here")
    ap.add_argument("--plot", action="append", default=[], metavar="NAME.FIELD",
                    help="live-plot a numeric field, e.g. OP_SOH_CORE.temp_c (repeatable)")
    ap.add_argument("--seconds", type=float, help="stop after this long (default: Ctrl+C)")
    ap.add_argument("--quiet", action="store_true", help="do not echo records to the terminal")
    args = ap.parse_args()

    csv_file = open(args.csv, "w", newline="") if args.csv else None
    writer = csv.writer(csv_file) if csv_file else None
    if writer:
        writer.writerow(["t", "name", "src", "cdh_ms", "field", "value"])

    with open(args.out, "w") as jsonl:
        rec = Recorder(jsonl, writer, echo=not args.quiet)
        with BoardClient(args.host, args.port, on_telemetry=rec.handle) as board:
            try:
                for tlm_id, period in args.tlm:
                    board.tlm_stream(tlm_id, period)
                if not args.no_can:
                    board.can_forward(True, args.can[0], args.can[1])
                print(f"logging to {args.out} (Ctrl+C to stop)")
                if args.plot:
                    _run_plot(rec, args.plot, args.seconds)
                else:
                    time.sleep(args.seconds) if args.seconds else threading.Event().wait()
            except KeyboardInterrupt:
                pass
            finally:
                try:
                    board.all_streams_off()
                except (OSError, TimeoutError):
                    pass
                print(f"\n{rec.count} records written to {args.out}")
    if csv_file:
        csv_file.close()


if __name__ == "__main__":
    main()
