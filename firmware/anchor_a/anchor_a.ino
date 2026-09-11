/*
 * anchor_a.ino -- anchor A: the UWB anchor that carries the LoRa radio. One per
 * cell, on the cell's south wall, 6.7 m from its partner anchor B.
 *
 * Asleep, it sniffs the report channel (434.5 MHz) for 2 ms every 100 ms
 * (channel-activity detection) with the CPU in light sleep in between. A wake
 * list carries a 110-symbol preamble -- longer than the sniff period -- so it is
 * never missed (verified on the bench, 4-12-2).
 *
 * On a wake list:
 *   own cell listed     -> drive the GPIO line to wake anchor B, start ranging
 *   own cell not listed -> stop at once and put B to sleep, even if UWB traffic
 *                          can still be heard through the wall (3-5-1)
 * Safety net: no wake list for SAFETY_SLEEP_MS -> sleep on its own.
 *
 * Current at the battery (table 4-9): 24.0 mA sniffing with TEST_FIRMWARE,
 * about 4.5 mA in production; 121 mA while ranging.
 *
 * Board: ESP32 + Ra-02 (HSPI) + BU01 (VSPI) + MP1584 + 2S 18650; a wire from
 * PARTNER_WAKE_OUT (GPIO32) to anchor B's GPIO34, and a common ground.
 */
#include "radio.h"
#include "DW1000Ranging.h"
#include "DW1000.h"
#include <esp_sleep.h>

// ============================================================================
#define CELL_ID        1          // 1..16   <-- set per board
#define ADELAY         16611      // antenna delay, from the calibration sketch
#define TEST_FIRMWARE  0          // 1 = CPU stays awake (for the multimeter)
// ============================================================================

static bool     uwb_up = false;
static uint32_t last_cmd = 0;
static char     addr[24];

void onRange() {
#if TEST_FIRMWARE
  DW1000Device *d = DW1000Ranging.getDistantDevice();
  Serial.printf("{\"cell\":%d,\"anchor\":\"A\",\"tag\":\"%X\",\"range\":%.3f}\n",
                CELL_ID, d->getShortAddress(), d->getRange());
#endif
}
void onNew(DW1000Device *d) {}
void onInactive(DW1000Device *d) {}

void uwb_start() {
  if (uwb_up) return;
  digitalWrite(PARTNER_WAKE_OUT, HIGH);        // anchor B first: it needs ~6 ms
  SPI.begin(DW_SCK, DW_MISO, DW_MOSI, DW_SS);
  DW1000Ranging.initCommunication(DW_RST, DW_SS, DW_IRQ);
  DW1000.setAntennaDelay(ADELAY);
  DW1000Ranging.attachNewRange(onRange);
  DW1000Ranging.attachNewDevice(onNew);
  DW1000Ranging.attachInactiveDevice(onInactive);
  DW1000Ranging.startAsAnchor(addr, DW1000.MODE_LONGDATA_RANGE_ACCURACY, false);
  uwb_up = true;
  led(true);
}

void uwb_stop() {
  if (!uwb_up) return;
  DW1000.deepSleep();
  digitalWrite(PARTNER_WAKE_OUT, LOW);         // anchor B goes back to deep sleep
  uwb_up = false;
  led(false);
}

void on_wake_list(const FrWake *w) {
  last_cmd = millis();
  bool mine = (w->cells >> (CELL_ID - 1)) & 1;
  if (mine) uwb_start(); else uwb_stop();
#if TEST_FIRMWARE
  Serial.printf("{\"cell\":%d,\"cmd\":%d,\"cells\":\"0x%04X\",\"awake\":%d}\n",
                CELL_ID, w->h.seq, w->cells, mine);
#endif
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(PARTNER_WAKE_OUT, OUTPUT);
  digitalWrite(PARTNER_WAKE_OUT, LOW);
  Serial.begin(115200);
  // short address 0x0A00 + cell: the first two bytes, little-endian
  snprintf(addr, sizeof(addr), "%02X:0A:5B:D5:A9:9A:E2:9C", CELL_ID);
  if (!radio_begin(FREQ_REPORT_HZ)) {
    Serial.println("{\"role\":\"anchor_a\",\"error\":\"SX1278 not found\"}");
    while (true) { led(true); delay(100); led(false); delay(100); }
  }
  // the DW1000 powers up in idle and draws current: put it to sleep until needed
  SPI.begin(DW_SCK, DW_MISO, DW_MOSI, DW_SS);
  DW1000Ranging.initCommunication(DW_RST, DW_SS, DW_IRQ);
  DW1000.deepSleep();
  Serial.printf("{\"role\":\"anchor_a\",\"cell\":%d,\"uwb\":\"%s\"}\n", CELL_ID, addr);
}

void loop() {
  uint32_t t0 = millis();
  if (uwb_up) {
    // ranging; the CAD still runs so a new wake list is heard at once
    static uint32_t next_cad = 0;
    DW1000Ranging.loop();
    if ((int32_t)(t0 - next_cad) < 0) return;
    next_cad = t0 + CAD_PERIOD_MS;
  }
  if (radio_cad()) {
    uint8_t b[16];
    int k = radio_wait_packet(b, sizeof(b), 250);
    if (fr_ok(b, k, FR_WAKE) && k >= (int)sizeof(FrWake)) on_wake_list((const FrWake *)b);
  }
  if (uwb_up && millis() - last_cmd > SAFETY_SLEEP_MS) {
    uwb_stop();                                   // the server has gone quiet
#if TEST_FIRMWARE
    Serial.printf("{\"cell\":%d,\"event\":\"safety_sleep\"}\n", CELL_ID);
#endif
  }
  if (!uwb_up) {
    LoRa.sleep();
    uint32_t used = millis() - t0;
    uint32_t rest = used < CAD_PERIOD_MS ? CAD_PERIOD_MS - used : 1;
#if TEST_FIRMWARE
    delay(rest);
#else
    esp_sleep_enable_timer_wakeup((uint64_t)rest * 1000ULL);
    esp_light_sleep_start();
#endif
  }
}
