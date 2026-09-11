/*
 * radio.h -- the SX1278 on its own SPI bus, plus the two things the Arduino
 * LoRa library does not expose: channel-activity detection and a modem-busy
 * check.
 *
 * The SX1278 sits on the HSPI peripheral (pins in pins.h); the DW1000 keeps the
 * default SPI object on its own pins. Two buses mean the tag can hear beacons
 * while it ranges -- the old single-bus design had to stop one to use the other.
 *
 * Register map: SX1276/77/78/79 datasheet rev. 7, table 41.
 */
#ifndef HYBRID_V2_RADIO_H
#define HYBRID_V2_RADIO_H

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include "pins.h"
#include "protocol.h"

static SPIClass loraSPI(HSPI);

#define R_OP_MODE     0x01
#define R_IRQ_FLAGS   0x12
#define R_MODEM_STAT  0x18
#define MODE_LORA     0x80
#define M_STDBY       0x01
#define M_CAD         0x07
#define IRQ_CAD_DONE  0x04
#define IRQ_CAD_DET   0x01

static inline uint8_t sx_xfer(uint8_t reg, uint8_t val) {
  loraSPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);
  loraSPI.transfer(reg);
  uint8_t v = loraSPI.transfer(val);
  digitalWrite(LORA_SS, HIGH);
  loraSPI.endTransaction();
  return v;
}
static inline uint8_t sx_read(uint8_t r)             { return sx_xfer(r & 0x7F, 0); }
static inline void    sx_write(uint8_t r, uint8_t v) { sx_xfer(r | 0x80, v); }

/* Bring the radio up on `freq` with the common settings. */
static bool radio_begin(long freq) {
  loraSPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setSPI(loraSPI);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(freq)) return false;
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW_HZ);
  LoRa.setCodingRate4(LORA_CR_DENOM);
  LoRa.setSyncWord(LORA_SYNCWORD);
  LoRa.setTxPower(LORA_TX_DBM);
  LoRa.setPreambleLength(PREAMBLE_NORMAL);
  LoRa.enableCrc();
  return true;
}

/* One channel-activity check: about two symbol times, 2 ms at SF7/125 kHz.
 * True when a preamble is on the air. A stalled radio counts as quiet. */
static bool radio_cad(uint32_t timeout_ms = 20) {
  sx_write(R_OP_MODE, MODE_LORA | M_STDBY);
  sx_write(R_IRQ_FLAGS, 0xFF);
  sx_write(R_OP_MODE, MODE_LORA | M_CAD);
  uint32_t t0 = millis();
  while (millis() - t0 < timeout_ms) {
    uint8_t f = sx_read(R_IRQ_FLAGS);
    if (f & IRQ_CAD_DONE) {
      sx_write(R_IRQ_FLAGS, 0xFF);
      return (f & IRQ_CAD_DET) != 0;
    }
    delayMicroseconds(150);
  }
  return false;
}

/* Wait up to `ms` for one packet; returns its length (0 = nothing). The modem
 * keeps receiving past the deadline once a preamble has been detected, so a
 * long wake preamble that starts inside the window is not cut off. */
static int radio_wait_packet(uint8_t *buf, int cap, uint32_t ms) {
  uint32_t t0 = millis();
  while (true) {
    int n = LoRa.parsePacket();
    if (n > 0) {
      int k = 0;
      while (LoRa.available() && k < cap) buf[k++] = LoRa.read();
      return k;
    }
    bool busy = (sx_read(R_MODEM_STAT) & 0x03) != 0;   // signal detected / synced
    if (!busy && millis() - t0 >= ms) return 0;
    if (millis() - t0 > ms + 400) return 0;           // never hang
    delay(1);
  }
}

static inline void led(bool on) { digitalWrite(LED_PIN, on ? HIGH : LOW); }

#endif
