/*
 * pins.h -- the wiring of the node board.
 *
 * Two radios share the ESP32 but not the bus pins: the SX1278 sits on the
 * default VSPI pins, the DW1000 on its own set, which is what the two-layer
 * board routes. Keeping them apart avoids arbitrating one bus between a
 * timing-critical ranging chip and a slow control radio.
 */
#ifndef HYBRID_PINS_H
#define HYBRID_PINS_H

// ---------------------------------------------------- SX1278 (Ra-02), VSPI
#define LORA_SCK    18
#define LORA_MISO   19
#define LORA_MOSI   23
#define LORA_SS      5
#define LORA_RST    21
#define LORA_DIO0   22

// ------------------------------------------------------ DW1000 (BU01), HSPI
#define DW_SCK      26
#define DW_MISO     27
#define DW_MOSI     13
#define DW_SS        4
#define DW_RST      33
#define DW_IRQ      25

// --------------------------------------------- anchor A  <->  anchor B link
// Anchor B carries no LoRa radio. Its partner drives this line high to wake it
// from deep sleep, which is why the pair must share a wall and a cable.
#define PARTNER_WAKE_OUT  32     // on anchor A: drives the line
#define PARTNER_WAKE_IN   GPIO_NUM_34   // on anchor B: ext0 wake source
// GPIO34 is input-only and RTC-capable, which is what ext0 needs.

#define LED_PIN      2
#define VBAT_ADC    35           // 2S pack through a 1:4 divider

#endif
