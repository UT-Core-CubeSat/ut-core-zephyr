# Planned: bring up the CDH UART link on hardware

Status: brought up on the bench on 2026-12-04. Ping, LED control and CAN passthrough work, with the
CDH alone and with the GNSS board on CAN. The checklist below is kept as a bring-up reference. See `README.md` for what the app is.

## Before you start
- Confirm PC0 and PC1 (LPUART1) are actually broken out and wired on your board. The repo has no
  schematic notes, so this is unverified.
- The ESP32 bridge sketch (`tools/arduino/cdh_bridge/`) must be flashed, with `secrets.h` created
  from `secrets.h.example`. It worked on its own with a D1-to-D0 loopback.

## Steps
1. Wire the ESP32 to CDH (3.3 V logic, 115200 8N1):

   | ESP32 | CDH |
   |-------|-----|
   | D1 (TX) | PC0 (RX) |
   | D0 (RX) | PC1 (TX) |
   | GND | GND |

2. Build and flash from this directory:
   ```
   make build
   make flash
   ```
3. Watch the RTT logs in a second terminal (`make listen`). You should see
   `UART link up` and `uart_link_thread started`. If you see `UART link failed to start`, the
   error code says why (for example `-ENODEV` means the UART is not ready).
4. Join the board's Wi-Fi from the laptop:
   ```
   python tools/arduino/connect_board.py
   ```
5. Exercise every command:
   ```
   python tools/arduino/board_client.py ping
   python tools/arduino/board_client.py status
   python tools/arduino/board_client.py set 1 -20      # temp safe min, valid
   python tools/arduino/board_client.py set 1 500      # out of range, expect BAD_SETTING
   python tools/arduino/board_client.py set 99 1       # unknown id, expect BAD_SETTING
   python tools/arduino/board_client.py stream on 250
   python tools/arduino/board_client.py listen 10      # about 4 frames per second
   python tools/arduino/board_client.py stream on 50   # below the minimum, expect BAD_ARGS
   ```
6. Check disconnect safety: with streaming on, drop the laptop's Wi-Fi connection. The ESP32
   sends one `STREAM_CTRL(off)` frame to CDH, so streaming should stop (RTT shows
   `telemetry streaming off`). Reconnect and confirm streaming does **not** resume until you
   send `stream on` again.
7. Check CDH is unaffected:
   - No `Thread ... missed its check-in` errors in the RTT log while idle or streaming.
   - CAN behaviour is unchanged compared with the flight build.

## If something fails
- **Nothing comes back from `ping`:** with a scope or USB-serial adapter, check that bytes appear
  on the PC1 (CDH TX) line after a command. Check the TX/RX are crossed and the grounds are
  common. The ESP32's USB Serial Monitor shows `to_cdh` and `to_laptop` byte counters every
  5 seconds, which tells you which direction is silent.
- **Garbled replies or CRC errors:** check the baud rate (115200) and wiring length. The client
  prints the parser's CRC and length error counts after each command.
- **`UART link failed to start`:** check the RTT log for the error code, and that
  `CONFIG_UART_INTERRUPT_DRIVEN=y` made it into the build (`prj.conf` in this directory).

## Known gaps to decide on later
- **Battery setting (id 3):** no visible effect until CDH's `battery_pct()` stub is replaced
  with real EPS data.
- **Settings are RAM-only:** they reset to the `board_config.h` defaults on every boot, because
  CDH's FRAM save is a stub.
- **No authentication:** the Wi-Fi passphrase is the only protection. The frame's flags byte is
  reserved so a MAC can be added later without changing the format.
- **Status block is a placeholder:** `error_flags` is just CDH's pending fault code, and the
  block can grow once the team decides what telemetry to report.
- **Flight isolation check:** after any change, rebuild the flight app from a clean tree and
  compare `sha256sum build/apps/CDH/zephyr/zephyr.bin` before and after. The value at the time
  of writing was `4bfd7efdd3adf2d034a53f4467535a80de2a3790e279bc9b6c120a59e0f97494`, but it
  changes whenever flight code does, so re-record the baseline first.
