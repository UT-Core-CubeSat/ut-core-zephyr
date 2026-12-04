# CDH + UART link (bench/test variant, NOT for flight)

This app is the flight CDH application plus a UART command/telemetry link for talking to the board
from a laptop through an Arduino Nano ESP32 Wi-Fi bridge. It exists so that none of the UART code
is ever part of `apps/CDH`.

**Do not flash this to flight hardware.** The UART link, the runtime settings table and the
threshold overrides below are test aids only.

## How it stays out of the flight build

- Nothing under `apps/CDH/` outside this directory, nothing in `common/`, and nothing in
  `tests/host/` was changed to add it.
- `CMakeLists.txt` compiles the flight sources from `../src` unchanged. `src/main.c`
  `#include`s `../../src/main.c` so the UART glue can see its file-local state; `main.c` itself is
  not listed as a source (that would define every symbol twice).
- The flight build (`make build APP=apps/CDH`) is byte-identical with and without this directory.
  To re-check after any change, build the flight app from a clean tree and compare
  `sha256sum build/apps/CDH/zephyr/zephyr.bin` before and after.

## What it adds

| File | Purpose |
|------|---------|
| `src/packet_link.[ch]` | Pure-C frame builder, CRC-16/CCITT-FALSE and streaming parser. Kept separate from `main.c` so the host tests can build it |
| `src/main.c` | Everything else, in one file like the flight app: runtime settings table, threshold macro overrides, `#include` of CDH `main.c`, UART ISR, command handling, link thread, start-up |
| `prj.conf` | `SERIAL`, `UART_INTERRUPT_DRIVEN`, `RING_BUFFER` on top of `../prj.conf` |
| `tests/` | Host-side unit tests for the parser |

## CAN passthrough

The CDH receives CAN frames from the other boards, and this variant can forward them over the UART.
`CMakeLists.txt` passes `-Wl,--wrap=can_decode`, so each call the flight code makes to
`can_decode()` goes to `__wrap_can_decode()` in `src/main.c` first. It copies the raw frame into a
queue and then calls the real function, so **no flight code is edited** and CAN handling is
unchanged. The link thread drains the queue, which keeps UART transmit time off CDH's CAN thread.
If the queue overflows, frames are dropped and counted (`LINK_STATS.can_queue_dropped`).

Check that the tap is active after a build with
`arm-zephyr-eabi-objdump -d build/apps/CDH/UART/zephyr/zephyr.elf --disassemble=can_process_thread | grep decode`.
It should show `__wrap_can_decode`.

## Protocol

The wire format, commands, status codes and golden test vectors are specified in
[`tools/arduino/README.md`](../../../tools/arduino/README.md). `tools/arduino/packet_proto.py` is
the reference implementation; `src/packet_link.c` mirrors its parser exactly.

Commands: PING, STATUS_REQ, SET_SETTING (id u8, value u16), STREAM_CTRL (enable u8, period_ms u16;
`enable=0` stops every stream), CAN_FWD, TLM_CTRL, GET_TLM, GET_CAN (see `tools/arduino/README.md`),
SET_LED (led u8 0..2, state u8 0/1). SET_LED uses the same `gpio_pin_set_dt()` call as
`apps/tests/blinky`. led0 also pulses on CAN activity and led2 answers CAN `OP_SET_LED`, so CDH can
overwrite either; led1 is spare and the cleanest to test with.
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

| Arduino Nano ESP32 | CDH board |
|--------------------|-----------|
| TX1 (D1) | J4, **rightmost pin** (PC0, LPUART1 RX) |
| RX0 (D0) | J4, the other pin (PC1, LPUART1 TX) |
| GND (unlabeled pin between RST and D2) | GND, e.g. J2 pin 1 |

J4 is the UART header of the chip flashed through J2, and was confirmed against the GNSS board
markings. Logs stay on RTT (`make listen`), which keeps the UART free.

The link thread is deliberately **not** registered with `common/health.h`. A bench-only thread
must not be able to raise `FAULT_THREAD_HUNG`, and it must not use CDH's last free health slot.

## Build, test, run

From `apps/CDH` run `make build UART` (same for `flash`, `debug`, `gdb`), or from this directory run `make build`:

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
python tools/arduino/board_client.py led 1 on
python tools/arduino/board_client.py listen 10
```

## Limitations

- Hardware status (tested on the bench, 2026-12-04): the link, SET_LED and CAN passthrough work.
  With the CDH board alone it logged the expected status and link-stats records. With the GNSS
  board connected over CAN it also logged the GNSS data. Not yet covered: other boards, the
  Helmholtz cage, long runs, and the GET_CAN / TLM_CTRL fallbacks beyond the host tests.
- The nested build directory `build/apps/CDH/UART` lives inside the flight build directory
  `build/apps/CDH`, so a clean of the flight build also removes it. Just rebuild.
