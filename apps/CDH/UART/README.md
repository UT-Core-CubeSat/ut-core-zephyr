# CDH + UART link (bench/test variant, NOT for flight)

This app is the flight CDH application plus a UART command/telemetry link for talking to the board
from a laptop through an Arduino Nano ESP32 Wi-Fi bridge. It exists so that none of the UART code
is ever part of `apps/CDH`.

**Do not flash this to flight hardware.** The UART link, the runtime settings table and the
threshold overrides below are test aids only.

## How it stays out of the flight build

- Nothing under `apps/CDH/` outside this directory, nothing in `common/`, and nothing in
  `tests/host/` was changed to add it.
- `CMakeLists.txt` compiles the flight sources from `../src` unchanged. `src/cdh_uart_main.c`
  `#include`s `../../src/main.c` so the UART glue can see its file-local state; `main.c` itself is
  not listed as a source (that would define every symbol twice).
- The flight build (`make build APP=apps/CDH`) is byte-identical with and without this directory.
  To re-check after any change, build the flight app from a clean tree and compare
  `sha256sum build/apps/CDH/zephyr/zephyr.bin` before and after.

## What it adds

| File | Purpose |
|------|---------|
| `src/packet_link.[ch]` | Pure-C frame builder, CRC-16/CCITT-FALSE and streaming parser (host-testable) |
| `src/uart_link.[ch]` | UART RX interrupt, link thread, command handling, telemetry streaming |
| `src/cdh_settings.[ch]` | Runtime copies of three TBD thresholds, set via SET_SETTING |
| `src/cdh_uart_main.c` | Wrapper: overrides the threshold macros, includes CDH `main.c`, starts the link |
| `src/uart_cfg.h` | Link UART node, thread priority and stack size |
| `prj.conf` | `SERIAL`, `UART_INTERRUPT_DRIVEN`, `RING_BUFFER` on top of `../prj.conf` |
| `tests/` | Host-side unit tests for the parser |

## Protocol

The wire format, commands, status codes and golden test vectors are specified in
[`tools/arduino/README.md`](../../../tools/arduino/README.md). `tools/arduino/packet_proto.py` is
the reference implementation; `src/packet_link.c` mirrors its parser exactly.

Commands: PING, STATUS_REQ, SET_SETTING (id u8, value u16), STREAM_CTRL (enable u8, period_ms u16).
Telemetry streaming is off after every boot and the minimum period is 100 ms.

### Settings (SET_SETTING)

| ID | Setting | Range | Notes |
|----|---------|-------|-------|
| 1 | `TEMP_SAFE_MIN_C` | -100..125 | signed (int16, two's complement) |
| 2 | `TEMP_SAFE_MAX_C` | -100..125 | signed |
| 3 | `BATTERY_SAFE_PCT` | 0..100 | no visible effect yet: CDH's `battery_pct()` is a stub that returns 100 |

The wrapper redefines these three macros so CDH's own comparisons read the table. Values are
RAM-only (CDH's FRAM save is a stub) and reset to the `board_config.h` defaults on every boot.

### Status block

STATUS_REQ and telemetry report: `uptime_s` (u32), `state` (u8, the CDH mode: 0 SAFE, 1 STANDBY,
2 DOWNLINK, 3 EXPERIMENT, 4 PHOENIX) and `error_flags` (u8, the pending CDH fault: 0 none,
1 boot failed, 2 thread hung).

## Hardware

LPUART1, 115200 8N1, 3.3 V logic: PC0 = RX, PC1 = TX (board dts). Wire to the ESP32 bridge:

| ESP32 | CDH |
|-------|-----|
| D1 (TX) | PC0 (RX) |
| D0 (RX) | PC1 (TX) |
| GND | GND |

The repo has no schematic notes, so confirm that PC0/PC1 are actually broken out and wired on
your board. Logs stay on RTT (`make listen`), which keeps the UART free.

The link thread is deliberately **not** registered with `common/health.h`. A bench-only thread
must not be able to raise `FAULT_THREAD_HUNG`, and it must not use CDH's last free health slot.

## Build, test, run

From this directory (or `make build APP=apps/CDH/UART` from the repo root):

```
make build     # build CDH + UART link
make flash     # flash (west flash)
make listen    # RTT logs
make test      # host-side parser tests, no board needed
```

Then from the laptop, with the ESP32 bridge running (see `tools/arduino/README.md`):

```
python tools/arduino/connect_board.py
python tools/arduino/board_client.py ping
python tools/arduino/board_client.py status
python tools/arduino/board_client.py set 1 -20
python tools/arduino/board_client.py stream on 250
python tools/arduino/board_client.py listen 10
```

## Limitations

- Not yet exercised on hardware.
- The nested build directory `build/apps/CDH/UART` lives inside the flight build directory
  `build/apps/CDH`, so a clean of the flight build also removes it. Just rebuild.
