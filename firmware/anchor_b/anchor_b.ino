/*
 * anchor_b.ino -- anchor B: the UWB anchor without a LoRa radio (thesis 3-2-2:
 * one control radio per cell is enough, sixteen instead of thirty-two).
 *
 * It spends its life in deep sleep (3.7 mA at the battery -- the board floor;
 * the chip alone would be microamperes). Anchor A of the same cell wakes it by
 * driving the wire on GPIO34 high; it ranges while the line stays high and goes
 * back to deep sleep the moment the line drops.
 *
 * Current at the battery (table 4-9): 3.70 mA asleep, 126 mA ranging.
 *
 * Board: ESP32 + BU01 (DW1000) + MP1584 + 2S 18650; GPIO34 wired to anchor A's
 * GPIO32, common ground. GPIO34 is input-only and RTC-capable, which ext0 needs;
 * add a 100 k pull-down so a loose wire reads as "sleep".
 */
#include <SPI.h>
#include <esp_sleep.h>
#include "DW1000Ranging.h"
#include "DW1000.h"
#include "pins.h"

// ============================================================================
#define CELL_ID    1              // 1..16   <-- set per board, same as its anchor A
#define ADELAY     16611
// ============================================================================

static char addr[24];

void onRange() {}
void onNew(DW1000Device *d) {}
void onInactive(DW1000Device *d) {}

void sleep_until_line_high() {
  esp_sleep_enable_ext0_wakeup(PARTNER_WAKE_IN, 1);
  esp_deep_sleep_start();                       // restarts from setup() on wake
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode((int)PARTNER_WAKE_IN, INPUT);
  snprintf(addr, sizeof(addr), "%02X:0B:5B:D5:A9:9A:E2:9C", CELL_ID);   // 0x0B00 + cell

  SPI.begin(DW_SCK, DW_MISO, DW_MOSI, DW_SS);
  DW1000Ranging.initCommunication(DW_RST, DW_SS, DW_IRQ);
  if (digitalRead((int)PARTNER_WAKE_IN) == LOW) {
    DW1000.deepSleep();                         // woken by power-on, not by A
    sleep_until_line_high();
  }
  DW1000.setAntennaDelay(ADELAY);
  DW1000Ranging.attachNewRange(onRange);
  DW1000Ranging.attachNewDevice(onNew);
  DW1000Ranging.attachInactiveDevice(onInactive);
  DW1000Ranging.startAsAnchor(addr, DW1000.MODE_LONGDATA_RANGE_ACCURACY, false);
  digitalWrite(LED_PIN, HIGH);
}

void loop() {
  DW1000Ranging.loop();
  static uint32_t low_since = 0;
  if (digitalRead((int)PARTNER_WAKE_IN) == LOW) {
    if (!low_since) low_since = millis();
    if (millis() - low_since > 50) {            // debounce the wire
      DW1000.deepSleep();
      digitalWrite(LED_PIN, LOW);
      sleep_until_line_high();
    }
  } else {
    low_since = 0;
  }
}
