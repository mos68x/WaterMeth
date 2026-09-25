// ESP32 wireless link test using ESP-NOW.
//
// Two boards: an INITIATOR sends numbered pings, a RESPONDER echoes each one
// straight back. The initiator prints a report every second with packet loss,
// round-trip time and signal strength (RSSI) in both directions.
//
// All frames are broadcast, so no MAC addresses need to be configured and
// there are no link-layer retries: the loss figure is the raw radio link.
//
// Role selection:
//   PlatformIO  -> use the "initiator" / "responder" envs in platformio.ini
//   Arduino IDE -> uncomment one of the #defines below for each board

// #define ROLE_INITIATOR
// #define ROLE_RESPONDER

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

#if defined(ROLE_INITIATOR) == defined(ROLE_RESPONDER)
#error "Define exactly one of ROLE_INITIATOR or ROLE_RESPONDER"
#endif

// ---------------------------------------------------------------------------
// Test settings (must match on both boards where noted)
// ---------------------------------------------------------------------------
static const uint8_t  WIFI_CHANNEL       = 1;     // both boards: 1..13
static const bool     LONG_RANGE_MODE    = false; // both boards: Espressif LR PHY
static const uint16_t PAYLOAD_SIZE       = 200;   // bytes per frame, 16..250
static const uint32_t PING_INTERVAL_MS   = 100;   // initiator: 10 pings/second
static const uint32_t REPORT_INTERVAL_MS = 1000;  // how often stats are printed
static const uint32_t PONG_TIMEOUT_MS    = 500;   // later pongs count as lost

#ifndef LED_PIN
#define LED_PIN 2  // on-board LED on most ESP32 devkits; flashes on each rx
#endif

// ---------------------------------------------------------------------------
// Packet format
// ---------------------------------------------------------------------------
static const uint32_t MAGIC = 0x57544D31;  // "WTM1", ignores foreign ESP-NOW traffic

enum PacketType : uint8_t { PKT_PING = 1, PKT_PONG = 2 };

struct __attribute__((packed)) PacketHeader {
  uint32_t magic;
  uint8_t  type;
  uint32_t seq;
  uint32_t sentUs;          // initiator timestamp, echoed back unchanged
  int8_t   rssiAtResponder; // RSSI of the ping as heard by the responder
};

static_assert(sizeof(PacketHeader) <= 16, "header must fit minimum payload");
static_assert(PAYLOAD_SIZE >= 16 && PAYLOAD_SIZE <= ESP_NOW_MAX_DATA_LEN,
              "PAYLOAD_SIZE out of range");

struct RxEvent {
  PacketHeader hdr;
  int8_t       rssi;
  uint32_t     rxUs;
  uint8_t      src[6];
  bool         payloadOk;
};

static const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static QueueHandle_t rxQueue;
static uint8_t txBuf[ESP_NOW_MAX_DATA_LEN];

// ---------------------------------------------------------------------------
// RSSI capture
// ---------------------------------------------------------------------------
// ESP-IDF 5.x (Arduino core 3.x) hands RSSI to the receive callback directly.
// ESP-IDF 4.x (Arduino core 2.x) does not, so sniff it in promiscuous mode.
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
static volatile int8_t lastSniffedRssi = 0;

static void IRAM_ATTR onPromiscuous(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
  const uint8_t *p = pkt->payload;
  // 24-byte 802.11 header, then action category 127 + Espressif OUI 18:FE:34.
  if (pkt->rx_ctrl.sig_len > 28 && p[24] == 127 &&
      p[25] == 0x18 && p[26] == 0xFE && p[27] == 0x34) {
    lastSniffedRssi = pkt->rx_ctrl.rssi;
  }
}
#endif

static void handleRx(const uint8_t *src, const uint8_t *data, int len, int8_t rssi) {
  if (len < (int)sizeof(PacketHeader)) return;
  RxEvent ev;
  memcpy(&ev.hdr, data, sizeof(PacketHeader));
  if (ev.hdr.magic != MAGIC) return;
  ev.rssi = rssi;
  ev.rxUs = micros();
  memcpy(ev.src, src, 6);

  // Check the filler bytes survived so corruption would be noticed.
  ev.payloadOk = (len == PAYLOAD_SIZE);
  for (int i = sizeof(PacketHeader); ev.payloadOk && i < len; i++) {
    if (data[i] != (uint8_t)(i ^ ev.hdr.seq)) ev.payloadOk = false;
  }
  xQueueSend(rxQueue, &ev, 0);
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  handleRx(info->src_addr, data, len, info->rx_ctrl->rssi);
}
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  handleRx(mac, data, len, lastSniffedRssi);
}
#endif

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static bool sendPacket(PacketType type, uint32_t seq, uint32_t sentUs, int8_t rssiAtResponder) {
  PacketHeader hdr = {MAGIC, type, seq, sentUs, rssiAtResponder};
  memcpy(txBuf, &hdr, sizeof(hdr));
  for (int i = sizeof(hdr); i < PAYLOAD_SIZE; i++) txBuf[i] = (uint8_t)(i ^ seq);
  return esp_now_send(BROADCAST, txBuf, PAYLOAD_SIZE) == ESP_OK;
}

static uint32_t ledOnMs = 0;

static void blink() {
  digitalWrite(LED_PIN, HIGH);
  ledOnMs = millis();
}

static void updateLed() {
  if (ledOnMs && millis() - ledOnMs > 20) {
    digitalWrite(LED_PIN, LOW);
    ledOnMs = 0;
  }
}

static const char *linkQuality(float lossPct, int rssi) {
  if (lossPct > 20 || rssi < -85) return "POOR";
  if (lossPct > 5 || rssi < -75) return "FAIR";
  if (lossPct > 1 || rssi < -65) return "GOOD";
  return "EXCELLENT";
}

static void setupRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  if (LONG_RANGE_MODE) {
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
  }
  esp_wifi_set_promiscuous(true);  // required to force the channel while unassociated
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
  wifi_promiscuous_filter_t filter = {.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT};
  esp_wifi_set_promiscuous_filter(&filter);
  esp_wifi_set_promiscuous_rx_cb(onPromiscuous);
#else
  esp_wifi_set_promiscuous(false);
#endif
  WiFi.setTxPower(WIFI_POWER_19_5dBm);  // max power

  rxQueue = xQueueCreate(32, sizeof(RxEvent));
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  Serial.printf("MAC %s  channel %u  payload %u B  %s\n", WiFi.macAddress().c_str(),
                WIFI_CHANNEL, PAYLOAD_SIZE, LONG_RANGE_MODE ? "LR mode" : "802.11b/g/n");
}

static void printMac(const uint8_t *m) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

// ---------------------------------------------------------------------------
// Initiator
// ---------------------------------------------------------------------------
#ifdef ROLE_INITIATOR

struct Window {
  uint32_t sent = 0, received = 0, late = 0, corrupt = 0;
  uint32_t rttMin = UINT32_MAX, rttMax = 0;
  uint64_t rttSum = 0;
  int32_t  rssiLocalSum = 0, rssiRemoteSum = 0;
  int8_t   rssiLocalMin = 0, rssiRemoteMin = 0;
};

static Window win;
static uint32_t totalSent = 0, totalReceived = 0;
static uint32_t seq = 0;
static uint32_t nextPingMs = 0, nextReportMs = 0;
static bool peerSeen = false;

static void report() {
  // Pongs can straddle a window boundary, so clamp at 0% loss.
  float loss = win.sent > win.received ? 100.0f * (win.sent - win.received) / win.sent : 0;
  float totalLoss =
      totalSent > totalReceived ? 100.0f * (totalSent - totalReceived) / totalSent : 0;

  if (win.received == 0) {
    Serial.printf("[%6lus] sent %3lu  recv   0  loss 100.0%%  -- NO LINK (is the responder on?)\n",
                  millis() / 1000, win.sent);
  } else {
    int rssiLocal = win.rssiLocalSum / (int32_t)win.received;
    int rssiRemote = win.rssiRemoteSum / (int32_t)win.received;
    int worst = min(rssiLocal, rssiRemote);
    Serial.printf("[%6lus] sent %3lu  recv %3lu  loss %5.1f%%  "
                  "rtt %5.2f/%5.2f/%5.2f ms  "
                  "rssi here %4d (min %4d)  there %4d (min %4d)  "
                  "total loss %5.2f%%  %s",
                  millis() / 1000, win.sent, win.received, loss,
                  win.rttMin / 1000.0f, win.rttSum / (float)win.received / 1000.0f,
                  win.rttMax / 1000.0f,
                  rssiLocal, win.rssiLocalMin, rssiRemote, win.rssiRemoteMin,
                  totalLoss, linkQuality(loss, worst));
    if (win.late) Serial.printf("  late %lu", win.late);
    if (win.corrupt) Serial.printf("  CORRUPT %lu", win.corrupt);
    Serial.println();
  }
  win = Window();
}

static void handlePong(const RxEvent &ev) {
  if (ev.hdr.type != PKT_PONG) return;
  if (!peerSeen) {
    peerSeen = true;
    Serial.print("Responder found: ");
    printMac(ev.src);
    Serial.println();
  }
  blink();

  uint32_t rtt = ev.rxUs - ev.hdr.sentUs;
  if (rtt > PONG_TIMEOUT_MS * 1000) {
    win.late++;
    return;
  }
  if (!ev.payloadOk) win.corrupt++;

  win.received++;
  totalReceived++;
  win.rttSum += rtt;
  win.rttMin = min(win.rttMin, rtt);
  win.rttMax = max(win.rttMax, rtt);
  win.rssiLocalSum += ev.rssi;
  win.rssiRemoteSum += ev.hdr.rssiAtResponder;
  if (win.received == 1 || ev.rssi < win.rssiLocalMin) win.rssiLocalMin = ev.rssi;
  if (win.received == 1 || ev.hdr.rssiAtResponder < win.rssiRemoteMin)
    win.rssiRemoteMin = ev.hdr.rssiAtResponder;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(LED_PIN, OUTPUT);
  Serial.println("\n=== ESP-NOW link test: INITIATOR ===");
  setupRadio();
  Serial.println("Columns: rtt min/avg/max, rssi in dBm (here = pong at initiator, "
                 "there = ping at responder)");
  nextPingMs = millis();
  nextReportMs = millis() + REPORT_INTERVAL_MS;
}

void loop() {
  updateLed();
  uint32_t now = millis();

  if ((int32_t)(now - nextPingMs) >= 0) {
    nextPingMs += PING_INTERVAL_MS;
    if (sendPacket(PKT_PING, seq++, micros(), 0)) {
      win.sent++;
      totalSent++;
    }
  }

  if ((int32_t)(now - nextReportMs) >= 0) {
    nextReportMs += REPORT_INTERVAL_MS;
    report();
  }

  // Wait for a pong until the next scheduled event.
  int32_t waitMs = min((int32_t)(nextPingMs - now), (int32_t)(nextReportMs - now));
  if (waitMs < 0) waitMs = 0;
  RxEvent ev;
  if (xQueueReceive(rxQueue, &ev, pdMS_TO_TICKS(waitMs)) == pdTRUE) {
    handlePong(ev);
    while (xQueueReceive(rxQueue, &ev, 0) == pdTRUE) handlePong(ev);
  }
}

#endif  // ROLE_INITIATOR

// ---------------------------------------------------------------------------
// Responder
// ---------------------------------------------------------------------------
#ifdef ROLE_RESPONDER

static uint32_t winPings = 0, winMissed = 0, winCorrupt = 0;
static int32_t  winRssiSum = 0;
static int8_t   winRssiMin = 0;
static bool     haveLastSeq = false;
static uint32_t lastSeq = 0;
static uint32_t nextReportMs = 0;

static void handlePing(const RxEvent &ev) {
  if (ev.hdr.type != PKT_PING) return;

  // Echo immediately so the initiator's RTT is as tight as possible.
  sendPacket(PKT_PONG, ev.hdr.seq, ev.hdr.sentUs, ev.rssi);
  blink();

  if (!haveLastSeq) {
    Serial.print("Initiator found: ");
    printMac(ev.src);
    Serial.println();
  } else if (ev.hdr.seq < lastSeq) {
    Serial.println("Initiator restarted, resetting sequence tracking");
  } else if (ev.hdr.seq > lastSeq + 1) {
    winMissed += ev.hdr.seq - lastSeq - 1;
  }
  haveLastSeq = true;
  lastSeq = ev.hdr.seq;

  if (!ev.payloadOk) winCorrupt++;
  winPings++;
  winRssiSum += ev.rssi;
  if (winPings == 1 || ev.rssi < winRssiMin) winRssiMin = ev.rssi;
}

static void report() {
  if (winPings == 0) {
    Serial.printf("[%6lus] no pings received (is the initiator on, same channel?)\n",
                  millis() / 1000);
  } else {
    uint32_t expected = winPings + winMissed;
    Serial.printf("[%6lus] pings %3lu  missed %3lu (%5.1f%%)  rssi avg %4ld  min %4d",
                  millis() / 1000, winPings, winMissed, 100.0f * winMissed / expected,
                  winRssiSum / (int32_t)winPings, winRssiMin);
    if (winCorrupt) Serial.printf("  CORRUPT %lu", winCorrupt);
    Serial.println();
  }
  winPings = winMissed = winCorrupt = 0;
  winRssiSum = 0;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(LED_PIN, OUTPUT);
  Serial.println("\n=== ESP-NOW link test: RESPONDER ===");
  setupRadio();
  nextReportMs = millis() + REPORT_INTERVAL_MS;
}

void loop() {
  updateLed();
  uint32_t now = millis();
  if ((int32_t)(now - nextReportMs) >= 0) {
    nextReportMs += REPORT_INTERVAL_MS;
    report();
  }

  RxEvent ev;
  int32_t waitMs = (int32_t)(nextReportMs - millis());
  if (waitMs < 0) waitMs = 0;
  if (xQueueReceive(rxQueue, &ev, pdMS_TO_TICKS(waitMs)) == pdTRUE) {
    handlePing(ev);
  }
}

#endif  // ROLE_RESPONDER

