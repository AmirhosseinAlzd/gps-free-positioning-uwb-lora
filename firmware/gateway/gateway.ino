/*
 * gateway.ino -- a fixed LoRa node. It only ever transmits (thesis 3-2-2):
 * one short beacon on 433.0 MHz carrying its id, on its own clock, then sleep.
 *
 * Fourteen of these: eight in the yard (ids 1..8 = G1..G8) and six on the
 * building walls (ids 9..14 = I1..I6). Each gets a slightly different period
 * (1000 ms + a stagger) so that no two can lock into a permanent collision;
 * with a 3 % duty cycle each, collisions stay rare and transient.
 *
 * Current at the battery (table 4-9): 25.0 mA with TEST_FIRMWARE (CPU awake),
 * about 8 mA in production (CPU in light sleep between beacons).
 *
 * Board: ESP32 DevKit + Ra-02 (SX1278) + MP1584 buck + 2S 18650.
 * Library: LoRa (Sandeep Mistry).
 */
#include "radio.h"
#include <esp_sleep.h>

// ============================================================================
#define GW_ID          1          // 1..14   <-- set per board
#define TEST_FIRMWARE  0          // 1 = keep the CPU awake (for the multimeter)
// ============================================================================

// distinct offsets, the same table the simulator uses
static const uint16_t STAGGER_MS[14] = {0, 37, 71, 23, 59, 11, 47, 83, 29, 67, 5, 41, 89, 17};
#define PERIOD_MS (BEACON_PERIOD_MS + STAGGER_MS[(GW_ID - 1) % 14])

static uint8_t seq = 0;

uint8_t battery_pct() {
  float v = analogRead(VBAT_ADC) / 4095.0f * 3.3f * 4.0f;   // 1:4 divider
  return (uint8_t)constrain((v - 6.4f) / (8.4f - 6.4f) * 100.0f, 0, 100);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  analogReadResolution(12);
  if (!radio_begin(FREQ_BEACON_HZ)) {
    Serial.println("{\"role\":\"gateway\",\"error\":\"SX1278 not found\"}");
    while (true) { led(true); delay(100); led(false); delay(100); }
  }
  Serial.printf("{\"role\":\"gateway\",\"id\":%d,\"period_ms\":%d}\n", GW_ID, PERIOD_MS);
  randomSeed(esp_random());
  delay(random(PERIOD_MS));        // do not start in step with the others
}

void loop() {
  uint32_t t0 = millis();
  FrBeacon b = { { FR_MAGIC, FR_BEACON, GW_ID, seq++ }, battery_pct() };
  led(true);
  LoRa.idle();
  LoRa.beginPacket();
  LoRa.write((uint8_t *)&b, sizeof(b));
  LoRa.endPacket();                // blocking, ~31 ms at SF7
  led(false);
  LoRa.sleep();                    // registers kept; wakes on the next SPI access

  uint32_t used = millis() - t0;
  uint32_t rest = PERIOD_MS > used ? PERIOD_MS - used : 0;
#if TEST_FIRMWARE
  delay(rest);
#else
  Serial.flush();
  esp_sleep_enable_timer_wakeup((uint64_t)rest * 1000ULL);
  esp_light_sleep_start();
#endif
}
