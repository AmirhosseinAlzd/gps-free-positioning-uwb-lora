/*
 * sink.ino -- the one LoRa node with a cable: USB to the laptop running the
 * server, powered from it (thesis 3-2-2: no Wi-Fi, no external infrastructure).
 *
 *   receives every tag report on 434.5 MHz and prints it as one JSON line
 *   keeps the latest wake list the server sent it
 *   when a report says the tag is listening (flag RX), transmits that wake
 *   list at once with a 110-symbol preamble -- the tag hears it in its window
 *   and every anchor A hears it through its 100 ms channel sniff
 *
 * Serial, 115200 baud:
 *   out  {"t":"hello"}                                          at start
 *   out  {"t":"rep","ms":..,"tag":1,"seq":..,"rx":1,"uwb":1,
 *         "gw":{"3":-78,...},"snr":{"3":6.5,...},
 *         "rounds":[[age_ms,{"0x0A05":5.23,...}],...],"prssi":-60,"psnr":9.0}
 *   out  {"t":"cmdtx","ms":..,"seq":..,"tag":1,"mode":1,"cells":"0x0020"}
 *   in   CMD <seq> <tag> <mode> <cells hex>     cache this wake list
 *   in   SEND                                   transmit the cached list now
 *   in   PING                                   -> {"t":"pong"}
 *
 * Board: ESP32 + Ra-02 on HSPI, USB to the laptop.
 */
#include "radio.h"

static FrWake cmd = { { FR_MAGIC, FR_WAKE, 0, 0 }, 1, 0, 0 };
static char line[64];
static int  line_n = 0;

void send_cmd() {
  LoRa.idle();
  LoRa.setPreambleLength(PREAMBLE_WAKE);
  LoRa.beginPacket();
  LoRa.write((uint8_t *)&cmd, sizeof(cmd));
  LoRa.endPacket();                             // ~145 ms, blocking on purpose
  LoRa.setPreambleLength(PREAMBLE_NORMAL);
  Serial.printf("{\"t\":\"cmdtx\",\"ms\":%lu,\"seq\":%u,\"tag\":%u,\"mode\":%u,"
                "\"cells\":\"0x%04X\"}\n", millis(), cmd.h.seq, cmd.tag, cmd.mode, cmd.cells);
}

void read_serial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[line_n] = 0;
      unsigned s, t, m, cells;
      if (sscanf(line, "CMD %u %u %u %x", &s, &t, &m, &cells) == 4) {
        cmd.h.seq = s; cmd.tag = t; cmd.mode = m; cmd.cells = cells;
      } else if (!strcmp(line, "SEND")) {
        send_cmd();
      } else if (!strcmp(line, "PING")) {
        Serial.println("{\"t\":\"pong\"}");
      }
      line_n = 0;
    } else if (line_n < (int)sizeof(line) - 1) {
      line[line_n++] = c;
    }
  }
}

void print_report(const uint8_t *p, int n, bool *rx) {
  int k = 5;
  uint8_t flags = p[4];
  *rx = flags & REP_FLAG_RX;
  Serial.printf("{\"t\":\"rep\",\"ms\":%lu,\"tag\":%u,\"seq\":%u,\"rx\":%d,\"uwb\":%d,\"gw\":{",
                millis(), p[2], p[3], (flags & REP_FLAG_RX) ? 1 : 0, (flags & REP_FLAG_UWB) ? 1 : 0);
  uint8_t ngw = p[k++];
  char snr[200];
  int sn = 0;
  snr[0] = 0;
  for (int i = 0; i < ngw && k + 3 <= n; i++, k += 3) {
    Serial.printf("%s\"%u\":%d", i ? "," : "", p[k], (int8_t)p[k + 1]);
    sn += snprintf(snr + sn, sizeof(snr) - sn, "%s\"%u\":%.2f", i ? "," : "", p[k],
                   (int8_t)p[k + 2] / 4.0);
  }
  Serial.printf("},\"snr\":{%s},\"rounds\":[", snr);
  uint8_t nr = k < n ? p[k++] : 0;
  for (int i = 0; i < nr && k + 2 <= n; i++) {
    uint8_t age = p[k++], m = p[k++];
    Serial.printf("%s[%u,{", i ? "," : "", age * 10);
    for (int j = 0; j < m && k + 4 <= n; j++, k += 4) {
      uint16_t sh = p[k] | (p[k + 1] << 8), cm = p[k + 2] | (p[k + 3] << 8);
      Serial.printf("%s\"0x%04X\":%.2f", j ? "," : "", sh, cm / 100.0);
    }
    Serial.print("}]");
  }
  Serial.printf("],\"prssi\":%d,\"psnr\":%.1f}\n", LoRa.packetRssi(), LoRa.packetSnr());
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  if (!radio_begin(FREQ_REPORT_HZ)) {
    Serial.println("{\"t\":\"error\",\"what\":\"SX1278 not found\"}");
    while (true) { led(true); delay(100); led(false); delay(100); }
  }
  Serial.println("{\"t\":\"hello\",\"role\":\"sink\"}");
}

void loop() {
  read_serial();
  int n = LoRa.parsePacket();
  if (n <= 0) return;
  uint8_t p[REP_MAX];
  int k = 0;
  while (LoRa.available() && k < (int)sizeof(p)) p[k++] = LoRa.read();
  if (!fr_ok(p, k, FR_REPORT) || k < 7) return;
  led(true);
  bool rx = false;
  print_report(p, k, &rx);
  if (rx) send_cmd();                           // the tag is listening right now
  led(false);
}
