/*
 * tag.ino -- the mobile node. It listens, records, forwards; it computes nothing
 * (thesis 2-2-2: all processing is on the server).
 *
 *   433.0 MHz  listens to every gateway beacon, keeps RSSI and SNR per gateway
 *   434.5 MHz  sends a report to the sink: 1 a second outdoors, 2 a second
 *              indoors; indoors each report carries the last five 100 ms UWB
 *              ranging rounds, so fixes stay at 10 a second while the single
 *              SX1278 is away from 433.0 MHz as little as possible
 *              once a second it then listens CMD_WINDOW_MS for the wake list:
 *              mode 1 = indoors -> UWB on, mode 0 = outdoors -> UWB asleep
 *   UWB        DS-TWR tag; it ranges with whichever anchors are awake, which
 *              are exactly the ones the server woke
 *
 * Nothing blocks: LoRa transmits asynchronously and the downlink window is
 * polled, so DW1000Ranging.loop() keeps running through both.
 *
 * Board: ESP32 DevKit + Ra-02 (SX1278, HSPI) + BU01 (DW1000, VSPI) + 2S 18650.
 * Libraries: LoRa (Sandeep Mistry), arduino-dw1000 (thotro).
 */
#include "radio.h"
#include "DW1000Ranging.h"
#include "DW1000.h"

// ============================================================================
#define TAG_ID     1
#define ADELAY     16611                        // antenna delay, from calibration
#define TAG_ADDR   "7D:00:22:EA:82:60:3B:9C"
#define DEBUG      1                            // JSON lines on USB serial
// ============================================================================

enum { ST_LISTEN, ST_TX, ST_RXWIN };
static int      st = ST_LISTEN;
static uint8_t  mode = 0;                       // set by the wake list
static uint8_t  seq = 0;
static uint32_t next_report = 500, next_rxwin = 500, st_t0 = 0;
static bool     want_rx = false;

// the last beacon heard from each gateway since the previous report
struct Heard { int8_t rssi; int8_t snr4; bool fresh; };
static Heard heard[15];

// UWB rounds: every ROUND_MS the ranges heard in that window are closed
#define MAXR 8
struct Round { uint32_t t; uint8_t n; uint16_t sh[MAXR]; uint16_t cm[MAXR]; };
static Round rounds[ROUNDS_PER_REPORT], cur;
static uint8_t n_rounds = 0;
static uint32_t round_t0 = 0;
static bool uwb_up = false;

// ------------------------------------------------------------------ UWB
void onRange() {
  DW1000Device *d = DW1000Ranging.getDistantDevice();
  uint16_t sh = d->getShortAddress();
  float r = d->getRange();
  if (r < 0 || r > 60) return;
  for (int i = 0; i < cur.n; i++)
    if (cur.sh[i] == sh) { cur.cm[i] = (uint16_t)(r * 100); return; }
  if (cur.n < MAXR) { cur.sh[cur.n] = sh; cur.cm[cur.n] = (uint16_t)(r * 100); cur.n++; }
}
void onNew(DW1000Device *d) {}
void onInactive(DW1000Device *d) {}

void uwb_start() {
  if (uwb_up) return;
  SPI.begin(DW_SCK, DW_MISO, DW_MOSI, DW_SS);   // before initCommunication: its
  DW1000Ranging.initCommunication(DW_RST, DW_SS, DW_IRQ);   // own SPI.begin() is then a no-op
  DW1000.setAntennaDelay(ADELAY);
  DW1000Ranging.attachNewRange(onRange);
  DW1000Ranging.attachNewDevice(onNew);
  DW1000Ranging.attachInactiveDevice(onInactive);
  DW1000Ranging.startAsTag(TAG_ADDR, DW1000.MODE_LONGDATA_RANGE_ACCURACY, false);
  uwb_up = true;
  round_t0 = millis();
  cur.n = 0;
  n_rounds = 0;
}

void uwb_stop() {
  if (!uwb_up) return;
  DW1000.deepSleep();
  uwb_up = false;
  n_rounds = 0;
}

void close_round(uint32_t now) {
  cur.t = now;
  if (n_rounds < ROUNDS_PER_REPORT) rounds[n_rounds++] = cur;
  else {                                        // keep the newest five
    for (int i = 1; i < ROUNDS_PER_REPORT; i++) rounds[i - 1] = rounds[i];
    rounds[ROUNDS_PER_REPORT - 1] = cur;
  }
  cur.n = 0;
}

// ------------------------------------------------------------------ LoRa
void listen_beacons() {
  int n = LoRa.parsePacket();                   // re-arms single receive
  if (n <= 0) return;
  uint8_t b[16];
  int k = 0;
  while (LoRa.available() && k < (int)sizeof(b)) b[k++] = LoRa.read();
  if (!fr_ok(b, k, FR_BEACON)) return;
  uint8_t id = b[2];
  if (id < 1 || id > 14) return;
  heard[id].rssi = (int8_t)constrain(LoRa.packetRssi(), -127, 0);
  heard[id].snr4 = (int8_t)constrain((int)(LoRa.packetSnr() * 4), -128, 127);
  heard[id].fresh = true;
}

int build_report(uint8_t *p, uint8_t flags) {
  int k = 0;
  p[k++] = FR_MAGIC; p[k++] = FR_REPORT; p[k++] = TAG_ID; p[k++] = seq++;
  p[k++] = flags;
  int ngw_at = k++;
  uint8_t ngw = 0;
  for (int id = 1; id <= 14; id++) {
    if (!heard[id].fresh) continue;
    p[k++] = id; p[k++] = (uint8_t)heard[id].rssi; p[k++] = (uint8_t)heard[id].snr4;
    heard[id].fresh = false;
    ngw++;
  }
  p[ngw_at] = ngw;
  uint32_t now = millis();
  uint8_t nr = uwb_up ? n_rounds : 0;
  p[k++] = nr;
  for (int i = 0; i < nr && k < REP_MAX - 4 - 4 * MAXR; i++) {
    Round &r = rounds[i];
    p[k++] = (uint8_t)min((now - r.t) / 10, (uint32_t)255);
    p[k++] = r.n;
    for (int j = 0; j < r.n; j++) {
      p[k++] = r.sh[j] & 0xFF; p[k++] = r.sh[j] >> 8;
      p[k++] = r.cm[j] & 0xFF; p[k++] = r.cm[j] >> 8;
    }
  }
  n_rounds = 0;
  return k;
}

void apply_wake(const uint8_t *b, int k) {
  if (!fr_ok(b, k, FR_WAKE) || k < (int)sizeof(FrWake)) return;
  const FrWake *w = (const FrWake *)b;
  if (w->tag != TAG_ID) return;
  if (w->mode != mode) {
    mode = w->mode;
    if (mode) uwb_start(); else uwb_stop();
#if DEBUG
    Serial.printf("{\"tag\":%d,\"event\":\"mode\",\"mode\":%d}\n", TAG_ID, mode);
#endif
  }
#if DEBUG
  Serial.printf("{\"tag\":%d,\"event\":\"wake_list\",\"cells\":\"0x%04X\"}\n", TAG_ID, w->cells);
#endif
}

// ------------------------------------------------------------------ main
void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  if (!radio_begin(FREQ_BEACON_HZ)) {
    Serial.println("{\"role\":\"tag\",\"error\":\"SX1278 not found\"}");
    while (true) { led(true); delay(100); led(false); delay(100); }
  }
  memset(heard, 0, sizeof(heard));
  Serial.printf("{\"role\":\"tag\",\"id\":%d}\n", TAG_ID);
}

void loop() {
  uint32_t now = millis();
  if (uwb_up) {
    DW1000Ranging.loop();
    if (now - round_t0 >= ROUND_MS) { round_t0 += ROUND_MS; close_round(now); }
  }

  switch (st) {
  case ST_LISTEN:
    listen_beacons();
    if ((int32_t)(now - next_report) >= 0) {
      next_report = now + (mode ? REPORT_IN_MS : REPORT_OUT_MS);
      want_rx = (int32_t)(now - next_rxwin) >= 0;
      if (want_rx) next_rxwin = now + CMD_EVERY_MS - 5;
      uint8_t pkt[REP_MAX];
      int n = build_report(pkt, (want_rx ? REP_FLAG_RX : 0) | (uwb_up ? REP_FLAG_UWB : 0));
      LoRa.idle();
      LoRa.setFrequency(FREQ_REPORT_HZ);
      LoRa.beginPacket();
      LoRa.write(pkt, n);
      LoRa.endPacket(true);                     // asynchronous
      led(true);
      st = ST_TX;
      st_t0 = now;
    }
    break;

  case ST_TX:
    if ((sx_read(R_IRQ_FLAGS) & 0x08) || now - st_t0 > 300) {   // TX done
      sx_write(R_IRQ_FLAGS, 0x08);
      led(false);
      if (want_rx) {
        st = ST_RXWIN;                          // parsePacket arms receive
        st_t0 = now;
      } else {
        LoRa.idle();
        LoRa.setFrequency(FREQ_BEACON_HZ);
        st = ST_LISTEN;
      }
    }
    break;

  case ST_RXWIN: {
    int n = LoRa.parsePacket();
    if (n > 0) {
      uint8_t b[16];
      int k = 0;
      while (LoRa.available() && k < (int)sizeof(b)) b[k++] = LoRa.read();
      apply_wake(b, k);
    }
    bool busy = (sx_read(R_MODEM_STAT) & 0x03) != 0;  // a preamble is coming in
    if (n > 0 || (!busy && now - st_t0 > CMD_WINDOW_MS) || now - st_t0 > CMD_WINDOW_MS + 300) {
      LoRa.idle();
      LoRa.setFrequency(FREQ_BEACON_HZ);
      st = ST_LISTEN;
    }
    break;
  }
  }
}
