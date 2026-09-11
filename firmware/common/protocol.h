/*
 * protocol.h -- the air interface, shared by every node.
 *
 * Copy the whole common/ folder into  <Arduino sketchbook>/libraries/hybrid_v2/
 * once; every sketch then #includes these files. The same numbers live in
 * core/config.py on the server side -- change them in both places or neither.
 *
 * Two LoRa channels (thesis 3-3-6):
 *   433.0 MHz  gateways -> tag       beacons, each gateway on its own clock
 *   434.5 MHz  tag -> sink           reports (RSSI of every beacon + UWB ranges)
 *              sink -> everyone      the wake list, with a 110-symbol preamble
 *                                    so the anchors' 100 ms channel sniff hears it
 */
#ifndef HYBRID_V2_PROTOCOL_H
#define HYBRID_V2_PROTOCOL_H

#include <stdint.h>

// ------------------------------------------------------------ radio
#define FREQ_BEACON_HZ    433000000L
#define FREQ_REPORT_HZ    434500000L
#define LORA_SF           7
#define LORA_BW_HZ        125000L
#define LORA_CR_DENOM     5
#define LORA_TX_DBM       17
#define LORA_SYNCWORD     0x3B
#define PREAMBLE_NORMAL   8          // symbols
#define PREAMBLE_WAKE     110        // > CAD_PERIOD_MS: verified on the bench (4-12-2)

// ------------------------------------------------------------ timing
#define BEACON_PERIOD_MS      1000   // plus a per-gateway stagger, see gateway.ino
#define REPORT_OUT_MS         1000   // tag outdoors: f = v/sigma = 1.4/5 -> 1 Hz
#define REPORT_IN_MS          500    // tag indoors: 2 reports a second...
#define ROUNDS_PER_REPORT     5      // ...each carrying five 100 ms ranging rounds
#define ROUND_MS              100    // = 10 fixes a second (f = 1.4/0.15)
#define CMD_EVERY_MS          1000   // the tag opens one downlink window a second
#define CMD_WINDOW_MS         200    // and listens this long for the wake list
#define CAD_PERIOD_MS         100    // anchor A sniffs the report channel this often
#define SAFETY_SLEEP_MS       5000   // no command for this long -> anchor sleeps
#define FLOOR_DBM             -120   // "not heard"

// ------------------------------------------------------------ numbering
// gateway radio ids 1..8 yard (G1..G8), 9..14 building (I1..I6)
// UWB short address: 0x0A00 + cell for anchor A, 0x0B00 + cell for anchor B
#define N_CELLS           16
#define SHORT_A(cell)     (0x0A00 + (cell))
#define SHORT_B(cell)     (0x0B00 + (cell))

// ------------------------------------------------------------ frames
#define FR_MAGIC   0xB5
enum {
  FR_BEACON = 0x01,     // gateway -> tag
  FR_REPORT = 0x10,     // tag -> sink
  FR_WAKE   = 0x20      // sink -> anchors and tag
};

// every frame starts with these four bytes
typedef struct __attribute__((packed)) {
  uint8_t magic, type, src, seq;
} FrHdr;

typedef struct __attribute__((packed)) {
  FrHdr   h;            // src = gateway radio id
  uint8_t battery_pct;
} FrBeacon;

/* A report is variable length:
 *   FrHdr  (src = tag id)
 *   uint8  flags     bit0: the tag is listening for a command after this
 *                    bit1: UWB is on
 *   uint8  n_gw
 *   n_gw  x { uint8 gw_id; int8 rssi_dbm; int8 snr_x4 }
 *   uint8  n_rounds
 *   n_rounds x { uint8 age_10ms; uint8 n; n x { uint16 short; uint16 range_cm } }
 * age_10ms is how long before the report the round closed, in 10 ms units.
 */
#define REP_FLAG_RX   0x01
#define REP_FLAG_UWB  0x02
#define REP_MAX       200

/* The wake list. Every anchor A reads `cells`; if its own bit is clear it goes
 * to sleep at once, even if it can still hear UWB traffic (thesis 3-5-1). The
 * tag reads `mode`: 1 = indoors, UWB on, report every REPORT_IN_MS. */
typedef struct __attribute__((packed)) {
  FrHdr    h;           // src = 0 (the server), seq = command counter
  uint8_t  tag;
  uint8_t  mode;        // 0 outdoor, 1 indoor
  uint16_t cells;       // bit (c-1) set -> cell c awake
} FrWake;

static inline bool fr_ok(const uint8_t *b, int n, uint8_t type) {
  return n >= (int)sizeof(FrHdr) && b[0] == FR_MAGIC && b[1] == type;
}

#endif
