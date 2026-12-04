# Laptop <-> ESP32 <-> CDH packet link

Python reference implementation of the framed packet protocol used between the ground laptop
and the CDH board (laptop -> Wi-Fi/TCP -> Arduino Nano ESP32 -> UART -> CDH). The CDH C code
should match `packet_proto.py` and its test vectors.

## Wire format (big-endian)

| Field   | Size   | Notes |
|---------|--------|-------|
| Sync    | 2 B    | `A5 5A` |
| Flags   | 1 B    | Reserved, send `00` (room for auth / version later) |
| Length  | 1 B    | Payload bytes, max 64 |
| Type    | 1 B    | `01` COMMAND, `02` RESPONSE, `03` TELEMETRY |
| Seq     | 1 B    | Wraps at 255. Responses echo the command's Seq; telemetry has its own counter |
| Payload | 0-64 B | Byte 0 is the command / telemetry ID |
| CRC16   | 2 B    | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflect, no xorout) over Flags..last payload byte |

Parsers must reject Length > 64, drop frames with a bad CRC, and resync by scanning for the next
`A5 5A`.

## Commands (COMMAND payload)

| ID   | Name        | Arguments                         | Response data |
|------|-------------|-----------------------------------|---------------|
| `01` | PING        | none                              | none |
| `02` | STATUS_REQ  | none                              | status block |
| `03` | SET_SETTING | setting_id (u8), value (u16)      | new value (u16) |
| `04` | STREAM_CTRL | enable (u8), period_ms (u16)      | none |
| `05` | SET_LED     | led (u8, 0..2), state (u8, 0/1)   | echoes led, state |
| `06` | CAN_FWD     | enable (u8), op_min (u16), op_max (u16) | none |
| `07` | TLM_CTRL    | tlm_id (u8), period_ms (u16, 0 = off) | none |
| `08` | GET_TLM     | tlm_id (u8)                       | the item's block (no id byte) |
| `09` | GET_CAN     | src (u8, `FF` = any), op (u16)    | latest cached CAN frame block: src, op, cdh_ms, data |

RESPONSE payload is `[cmd_id, status, data...]`. Status: `00` OK, `01` unknown command,
`02` bad args/length, `03` busy, `04` setting not found or out of range, `05` not found
(GET_CAN has nothing cached for that opcode).

Streaming is off by default and must be off after a reset or lost connection. Minimum period is
100 ms. TELEMETRY payload is `[tlm_id, data...]`; `01` is the status block
(uptime_s u32, state u8, error_flags u8 -- placeholder until CDH's real data is defined).

## Telemetry (what comes back from CDH)

Two kinds, both sent as TELEMETRY frames. All streams are off after boot, and STREAM_CTRL(off) is
the master switch: it stops every item and CAN forwarding (the bridge sends it on disconnect).

**CAN passthrough** (`tlm_id 10`). Every CAN frame CDH receives is copied, undecoded, and
forwarded if its opcode is inside the range set with CAN_FWD. Payload:
`[10, src, op(2), cdh_uptime_ms(4), data...]`, data cut at 56 bytes. A new sensor or board needs no
CDH change, only a laptop decoder. Frames CDH only sends itself are not seen.

**CDH-local items**, streamed with TLM_CTRL or read once with GET_TLM:

| ID   | Item        | Contents |
|------|-------------|----------|
| `01` | STATUS      | uptime_s u32, state u8, error_flags u8 |
| `20` | SETTINGS    | temp_safe_min_c i16, temp_safe_max_c i16, battery_safe_pct u16 |
| `21` | LINK_STATS  | can_forwarded, can_queue_dropped, uart_rx_dropped, frame_crc_errors (u32 each) |

Minimum period is 100 ms. GET_CAN is the pull fallback for CAN data: CDH keeps the newest frame
for each of 16 (src, op) pairs.

### Logging and plotting

```
python board_log.py                                  # all CAN + status + link stats -> cdh_log_<time>.jsonl
python board_log.py --can 0x300 0x4FF --csv run.csv  # filter opcodes, also write a long-format CSV
python board_log.py --plot OP_SOH_CORE.temp_c        # live plot (needs: pip install matplotlib)
```

### Adding a new telemetry item

*Data from another board (CAN).* Add its opcode to `common/ops.h` as usual, then in `telemetry.py`:

```python
@can_decoder(ops.OP_MY_NEW_OP)
def _my_new_op(data):
    (value,) = struct.unpack(">h", data[:2])
    return {"value": value}
```

Add a test in `test_telemetry.py`. Nothing changes on CDH. Without a decoder the frame is still
logged as raw hex.

*A value from CDH itself.* In `apps/CDH/UART/src/main.c`: add a `PKT_TLM_*` id to `packet_link.h`,
a fill function, and one row in `tlm_items[]`. Then add a `@local_decoder` in `telemetry.py`.

`ops.py` reads opcode names from `common/ops.h`, so names stay in sync automatically.

## Bridge sketch (`cdh_bridge/`)

Runs on the Arduino Nano ESP32. It creates a WPA2 access point (`192.168.4.1`), accepts one TCP
client on port 5000 and forwards bytes both ways to CDH over UART. It does not parse frames.
When the TCP client disconnects it sends one `STREAM_CTRL(off)` frame to CDH so streaming stops.

1. Copy `cdh_bridge/secrets.h.example` to `cdh_bridge/secrets.h` and set the SSID and a long
   random passphrase (`secrets.h` is gitignored).
2. Open `cdh_bridge/cdh_bridge.ino` in the Arduino IDE, select **Arduino Nano ESP32**, upload
   (double-tap reset to enter the bootloader if the upload cannot find the board).
3. USB Serial Monitor at 115200 baud shows the AP IP, connects/disconnects and byte counters.
4. `HIDE_SSID` is 0 by default; set it to 1 once the link is stable, then add
   `802-11-wireless.hidden yes` to the laptop's NetworkManager profile.

Wiring to CDH (3.3 V logic, 115200 8N1): ESP32 D1 (TX) -> CDH RX, ESP32 D0 (RX) <- CDH TX,
and a common GND. For a bench test without CDH, jumper D1 to D0: every frame sent from the laptop
should come straight back.

## CDH side

The C implementation lives in [`apps/CDH/UART/`](../../apps/CDH/UART/README.md), a separate
bench-only app that builds the flight CDH sources plus the UART link, so none of it is part of
`apps/CDH`. Its parser is tested against the golden vectors below and cross-checked against
`packet_proto.py`.

## Joining the board's Wi-Fi (`connect_board.py`)

Reads the SSID and passphrase from `cdh_bridge/secrets.h` (and `HIDE_SSID` from the sketch) and
joins the network on Linux (NetworkManager), macOS or Windows. Standard library only.

```
python connect_board.py                # join, then wait until 192.168.4.1:5000 answers
python connect_board.py disconnect     # leave and remove the profile
python connect_board.py --dry-run      # print the commands, change nothing
```

- Linux defaults to a static address (`192.168.4.2/24`, no gateway); macOS and Windows default
  to DHCP. Override with `--static` or `--dhcp`. A static address on Windows needs an
  administrator terminal.
- While joined, that Wi-Fi adapter has no internet.
- Linux and macOS pass the passphrase as a command-line argument, so it is briefly visible in the
  process list. Windows writes a temporary profile file and deletes it right after.
- Status: the Linux commands mirror the `nmcli` steps that worked by hand against the board, but
  the script has only been run in `--dry-run` mode so far. The macOS and Windows paths are covered
  by command-construction tests only and have not been run on those systems.

## Golden vectors

```
PING              a5 5a 00 01 01 01 01 73 98
STATUS_REQ        a5 5a 00 01 01 02 02 16 a8
SET_SETTING 3=500 a5 5a 00 04 01 03 03 03 01 f4 05 ac
PING response     a5 5a 00 02 02 01 01 00 a3 fa
CRC("123456789")  0x29B1
```

## Usage

Run from this directory.

```
python -m unittest                 # protocol + loopback client tests, no hardware needed
python board_client.py ping        # needs the laptop joined to the board's Wi-Fi
python board_client.py status
python board_client.py set 3 500
python board_client.py stream on 250
python board_client.py led 2 on    # led0..led2, on/off
python board_client.py can on 0x300 0x4FF   # forward CAN opcodes (can off to stop)
python board_client.py tlm 0x20 1000        # stream SETTINGS every second
python board_client.py get 0x20             # one-shot read of a local item
python board_client.py getcan 0x410         # latest CAN frame seen for an opcode
python board_client.py listen 10
```

Defaults are `192.168.4.1:5000`; override with `--host` / `--port`. Standard library only.

With the current ESP32 echo sketch, requests come back unchanged and are ignored as commands
(their Type is COMMAND, not RESPONSE), so `ping` will time out. That is expected until CDH
answers. Use the golden vectors above to check the CDH parser directly.
