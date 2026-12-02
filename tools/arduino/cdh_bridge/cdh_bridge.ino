// CDH bridge: Wi-Fi access point + TCP server <-> UART to the CDH board.
//
//   laptop --Wi-Fi/TCP:5000--> [Nano ESP32] --UART (Serial0, D0=RX / D1=TX)--> CDH
//
// The ESP32 is a dumb byte pipe: it does not parse the packet protocol (see ../packet_proto.py).
// The one exception is disconnect safety: when the laptop's TCP connection drops, the bridge
// sends a single precomputed STREAM_CTRL(off) frame to CDH so telemetry streaming stops.
//
// Setup: copy secrets.h.example to secrets.h and set the SSID/passphrase (secrets.h is gitignored).
// Board: Arduino Nano ESP32. USB debug output uses Serial; Serial0 carries protocol bytes only.

#include <WiFi.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Missing secrets.h - copy secrets.h.example to secrets.h and fill it in."
#endif

// ---- Configuration -------------------------------------------------------------------------
#define UART_BAUD      115200
#define UART_RX_BUF    1024     // absorb CDH bursts while the TCP side is busy
#define TCP_PORT       5000
#define WIFI_CHANNEL   6
#define HIDE_SSID      0        // set to 1 once the connection is stable (hidden SSID)
#define MAX_CLIENTS    1
#define CHUNK_SIZE     128
#define WRITE_TIMEOUT_MS 50
#define STATS_PERIOD_MS  5000

// STREAM_CTRL(enable=0, period=100 ms), Seq 0. Generated with
// packet_proto.cmd_stream_ctrl(0, False, 100); regenerate if the frame format changes.
static const uint8_t STREAM_OFF_FRAME[] = {
  0xA5, 0x5A, 0x00, 0x04, 0x01, 0x00, 0x04, 0x00, 0x00, 0x64, 0x53, 0x8B
};

static WiFiServer server(TCP_PORT);
static WiFiClient client;
static bool hasClient = false;

static uint32_t bytesToCdh = 0;
static uint32_t bytesToLaptop = 0;
static uint32_t droppedToLaptop = 0;
static uint32_t lastStats = 0;

static void flushUartRx() {
  while (Serial0.available()) Serial0.read();
}

// Write a whole buffer to the TCP client; gives up after WRITE_TIMEOUT_MS so a stalled
// laptop cannot block the loop. Returns bytes actually sent.
static size_t writeToClient(const uint8_t *buf, size_t n) {
  size_t sent = 0;
  uint32_t start = millis();
  while (sent < n && client.connected()) {
    size_t w = client.write(buf + sent, n - sent);
    sent += w;
    if (w == 0) {
      if (millis() - start > WRITE_TIMEOUT_MS) break;
      delay(1);
    }
  }
  return sent;
}

static void handleDisconnect() {
  client.stop();
  hasClient = false;
  Serial0.write(STREAM_OFF_FRAME, sizeof(STREAM_OFF_FRAME));   // stop CDH telemetry, once
  Serial.println("client disconnected; sent STREAM_CTRL(off) to CDH");
}

void setup() {
  Serial.begin(115200);   // USB debug; do not block waiting for a monitor

  Serial0.setRxBufferSize(UART_RX_BUF);   // must be called before begin()
  Serial0.begin(UART_BAUD);

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1),
                    IPAddress(255, 255, 255, 0));
  bool ok = WiFi.softAP(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL, HIDE_SSID, MAX_CLIENTS);
  Serial.println(ok ? "AP up" : "AP FAILED");
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  server.begin();
  server.setNoDelay(true);   // do not hold small frames back
}

void loop() {
  // Accept a client only when none is connected.
  if (!hasClient) {
    WiFiClient incoming = server.available();
    if (incoming) {
      client = incoming;
      client.setNoDelay(true);
      hasClient = true;
      flushUartRx();   // do not deliver stale CDH output to a new session
      Serial.println("client connected");
    } else {
      flushUartRx();   // nobody to send to; keep the RX buffer from stalling
    }
  }

  if (hasClient) {
    // Laptop -> CDH
    uint8_t buf[CHUNK_SIZE];
    int avail = client.available();
    while (avail > 0) {
      int n = client.read(buf, min(avail, (int)sizeof(buf)));
      if (n <= 0) break;
      Serial0.write(buf, n);
      bytesToCdh += n;
      avail -= n;
    }

    // CDH -> laptop
    int uartAvail = Serial0.available();
    while (uartAvail > 0) {
      size_t n = Serial0.readBytes(buf, min(uartAvail, (int)sizeof(buf)));
      if (n == 0) break;
      size_t sent = writeToClient(buf, n);
      bytesToLaptop += sent;
      droppedToLaptop += n - sent;
      uartAvail -= n;
    }

    // Disconnect: the socket is closed and nothing is left to read.
    if (!client.connected() && client.available() == 0) {
      handleDisconnect();
    }
  }

  uint32_t now = millis();
  if (now - lastStats >= STATS_PERIOD_MS) {
    lastStats = now;
    Serial.printf("stats: client=%d to_cdh=%lu to_laptop=%lu dropped=%lu\n",
                  hasClient, (unsigned long)bytesToCdh, (unsigned long)bytesToLaptop,
                  (unsigned long)droppedToLaptop);
  }
}
