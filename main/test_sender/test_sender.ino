
// Sends the supplied JPEG using the existing RTOS receiver protocol.
// Target: ESP32-S3 using the Arduino ESP32 core.
// Open the board serial port at 115200 with newline enabled.
// Wait for PAIRED, then type 's' and Enter to send the photo and 3.3 V battery report.
// Type 'b' and Enter to send only the example battery report.
// No camera is implemented. Each reset restores the embedded photo.
// SEND <size> can still replace the RAM buffer with bytes from a PC.
// Startup verifies/saves C0 00 00 1C 3C 44 on the attached sender E32.
// Configure the receiver radio with matching settings separately.
//
// ESP32-S3 sender wiring (different from the home PCB/RTOS receiver):
//   E32 TXD -> ESP32-S3 GPIO 1 (RX)
//   E32 RXD <- ESP32-S3 GPIO 2 (TX)
//   E32 AUX -> ESP32-S3 GPIO 42
//   E32 M0  <- ESP32-S3 GPIO 14
//   E32 M1  <- ESP32-S3 GPIO 21
//   E32 GND <-> ESP32-S3 GND; use an adequately rated radio supply.
// For the native USB connector, enable USB CDC On Boot in Arduino IDE.

#include <Arduino.h>
#include <stdlib.h>
#include "test_image.h"

#if !defined(ARDUINO_ARCH_ESP32) || !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select an ESP32-S3 board using the Arduino ESP32 core."
#endif

// ===== protocol =====
// Frame: | SYNC | FLAGS | IMG_ID | SEQ(2,BE) | LEN | PAYLOAD (0-48) | CRC16(2,BE) |
// CRC16-CCITT (0x1021, init 0xFFFF) over FLAGS..PAYLOAD.
#ifndef LORA_PROTO_H
#define LORA_PROTO_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define SYNC_BYTE    0xAA
#define F_SYN        0x01
#define F_ACK        0x02
#define F_END        0x04
#define F_REQ        0x08   // last packet in window, please ACK now
#define F_RST        0x10
#define F_HELLO      0x20   // pairing
#define F_TEXT       0x40   // independent stop-and-wait text transport

#define MAX_PAYLOAD  48
#define HDR_LEN      6
#define MAX_FRAME    (HDR_LEN + MAX_PAYLOAD + 2)
#define WINDOW       32     // packets per window (bitmap = 32 bits)

typedef struct {
    uint8_t  flags;
    uint8_t  id;
    uint16_t seq;
    uint8_t  len;
    uint8_t  payload[MAX_PAYLOAD];
} frame_t;

typedef struct {
    uint8_t buf[MAX_FRAME];
    uint8_t n;
} parser_t;

static inline uint16_t crc16(const uint8_t *d, size_t n) {
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++)
            c = (c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1);
    }
    return c;
}

static inline uint32_t crc32(const uint8_t *d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *d++;
        for (int i = 0; i < 8; i++)
            c = (c & 1) ? (c >> 1) ^ 0xEDB88320u : (c >> 1);
    }
    return ~c;
}

static inline void put32(uint8_t *p, uint32_t v) {
    p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
}
static inline uint32_t get32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static inline size_t frame_build(uint8_t *out, uint8_t flags, uint8_t id,
                                 uint16_t seq, const uint8_t *pl, uint8_t len) {
    out[0] = SYNC_BYTE;
    out[1] = flags;
    out[2] = id;
    out[3] = seq >> 8;
    out[4] = seq & 0xFF;
    out[5] = len;
    if (len) memcpy(out + HDR_LEN, pl, len);
    uint16_t c = crc16(out + 1, 5 + len);
    out[HDR_LEN + len]     = c >> 8;
    out[HDR_LEN + len + 1] = c & 0xFF;
    return HDR_LEN + len + 2;
}

// Feed one received byte. Returns 1 when a CRC-valid frame is in *f.
static inline int parser_feed(parser_t *p, uint8_t b, frame_t *f) {
    if (p->n == 0 && b != SYNC_BYTE) return 0;
    p->buf[p->n++] = b;
    if (p->n < HDR_LEN) return 0;
    uint8_t len = p->buf[5];
    if (len > MAX_PAYLOAD) { p->n = 0; return 0; }
    uint8_t need = HDR_LEN + len + 2;
    if (p->n < need) return 0;
    p->n = 0;
    uint16_t rx = ((uint16_t)p->buf[need - 2] << 8) | p->buf[need - 1];
    if (crc16(p->buf + 1, need - 3) != rx) return 0;
    f->flags = p->buf[1];
    f->id    = p->buf[2];
    f->seq   = ((uint16_t)p->buf[3] << 8) | p->buf[4];
    f->len   = len;
    memcpy(f->payload, p->buf + HDR_LEN, len);
    return 1;
}

#endif

// ===== end protocol =====

#define LORA_RX_PIN 1  // ESP32-S3 RX <- E32 TXD
#define LORA_TX_PIN 2  // ESP32-S3 TX -> E32 RXD
#define AUX_PIN 42    // E32 AUX (output from radio)
#define M0_PIN  14    // E32 mode control 0
#define M1_PIN  21    // E32 mode control 1
HardwareSerial LoRaSerial(1); // UART1, independent of the PC serial console

#define MAX_IMAGE_SIZE (128u * 1024u)  // match the RTOS receiver
#define ACK_TIMEOUT_MS  6000
#define MAX_TRIES       8

static parser_t parser;
static uint8_t *img = nullptr;
static uint32_t imgSize = 0;
static uint16_t pktCount = 0;
static uint8_t  imgId = 0;
static bool paired = false;
static bool sendPending = false;
static bool batteryPending = false;
static bool radioReady = false;

// Battery telemetry uses millivolts: 3300 mV = 3.3 V.
static const char TEST_BATTERY[] =
    "kind=battery;v=1;vbat_mV=3000;vsys_mV=3284;vbus_mV=0;"
    "ibat_mA=0;ibus_mA=0;bat_temp_dC=205;die_temp_dC=135;sun=0;pg=0;"
    "charge_state=not charging;charge_enabled=0;inhibit=allowed;"
    "low=0;critical=0;fault=0000;events=000020000000";
static_assert(sizeof(TEST_BATTERY) - 1 <= 480, "Battery report exceeds receiver text limit");

// ---------- low-level ----------
// C0 ADDH ADDL SPED CHAN OPTION: 9600 8N1, 9.6 kbps air rate,
// channel 60 (922 MHz), transparent mode, push-pull AUX/TXD, FEC on, 20 dBm.
static const uint8_t RADIO_PARAMS[] = {0xC0, 0x00, 0x00, 0x1C, 0x3C, 0x44};

// Configuration must succeed before attempting the application handshake.
// Normal frame transmission below retains the sketches' advisory AUX wait.
static bool waitConfigAux() {
  uint32_t started = millis();
  while (digitalRead(AUX_PIN) == LOW) {
    if (millis() - started >= 2000) {
      Serial.println("E32 configuration: AUX stayed LOW");
      return false;
    }
    delay(1);
  }
  delay(3);
  return true;
}

static bool radioCommand(const uint8_t *command, size_t commandLen,
                         uint8_t *reply, size_t replyLen) {
  if (!waitConfigAux()) return false;
  while (LoRaSerial.available()) LoRaSerial.read();
  if (LoRaSerial.write(command, commandLen) != commandLen) {
    Serial.println("E32 configuration: UART write failed");
    return false;
  }
  LoRaSerial.flush();
  size_t received = 0;
  uint32_t started = millis();
  while (received < replyLen && millis() - started < 1500) {
    if (LoRaSerial.available()) reply[received++] = (uint8_t)LoRaSerial.read();
    else delay(1);
  }
  if (received != replyLen) {
    Serial.printf("E32 configuration: command %02X expected %u bytes, got %u\n",
                  command[0], (unsigned)replyLen, (unsigned)received);
    return false;
  }
  return waitConfigAux();
}

static bool configureRadio() {
  const uint8_t readCommand[] = {0xC1, 0xC1, 0xC1};
  uint8_t params[sizeof(RADIO_PARAMS)];
  digitalWrite(M0_PIN, HIGH);
  digitalWrite(M1_PIN, HIGH);
  delay(100);

  bool ok = false;
  do {
    if (!radioCommand(readCommand, sizeof(readCommand), params, sizeof(params))) break;
    if (params[0] != 0xC0) {
      Serial.println("E32 configuration: invalid parameter reply");
      break;
    }
    if (memcmp(params, RADIO_PARAMS, sizeof(params)) != 0) {
      Serial.println("Saving E32 settings: C0 00 00 1C 3C 44");
      if (!radioCommand(RADIO_PARAMS, sizeof(RADIO_PARAMS), params, sizeof(params))) break;
      delay(500);
      if (!radioCommand(readCommand, sizeof(readCommand), params, sizeof(params))) break;
      if (memcmp(params, RADIO_PARAMS, sizeof(params)) != 0) {
        Serial.println("E32 configuration: read-back mismatch");
        break;
      }
    }
    ok = true;
  } while (false);

  // Always leave configuration mode, including after a failed command.
  digitalWrite(M0_PIN, LOW);
  digitalWrite(M1_PIN, LOW);
  delay(100);
  bool normalReady = waitConfigAux();
  while (LoRaSerial.available()) LoRaSerial.read();
  if (!ok || !normalReady) return false;
  Serial.println("E32 settings verified: C0 00 00 1C 3C 44; normal mode");
  return true;
}

static void waitAux() {
  uint32_t t0 = millis();
  while (digitalRead(AUX_PIN) == LOW && millis() - t0 < 2000) delay(1);
  delay(3);
}

static void sendFrame(uint8_t flags, uint8_t id, uint16_t seq, const uint8_t *pl, uint8_t len) {
  uint8_t out[MAX_FRAME];
  size_t n = frame_build(out, flags, id, seq, pl, len);
  waitAux();
  LoRaSerial.write(out, n);   // one contiguous burst
  LoRaSerial.flush();
  delay(5);                // let AUX drop
  waitAux();               // wait until it's fully on the air
}

static bool waitFrame(frame_t &f, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (LoRaSerial.available()) {
      if (parser_feed(&parser, LoRaSerial.read(), &f)) return true;
    }
    delay(1);
  }
  return false;
}

// ---------- pairing ----------
static void tryPair() {
  static uint32_t last = 0;
  if (millis() - last < 2000) return;
  last = millis();
  sendFrame(F_HELLO, 0, 0, nullptr, 0);
  frame_t f;
  if (waitFrame(f, 2500) && f.flags == (F_HELLO | F_ACK)) {
    paired = true;
    // No auto-send; PC can push an image or you can send the embedded JPEG with 's'.
    Serial.println("*** PAIRED with receiver ***");
  } else {
    Serial.println("Searching for receiver...");
  }
}

// ---------- image transfer ----------
static void sendData(uint16_t seq, bool req) {
  uint32_t off = (uint32_t)seq * MAX_PAYLOAD;
  uint32_t rem = imgSize - off;
  uint8_t len = rem > MAX_PAYLOAD ? MAX_PAYLOAD : (uint8_t)rem;
  uint8_t flags = 0;
  if (seq == pktCount - 1) flags |= F_END;
  if (req)                 flags |= F_REQ;
  sendFrame(flags, imgId, seq, img + off, len);
}

// Send every packet in the window whose bit is NOT set in `have`.
// The highest missing one carries REQ so the receiver knows to ACK.
static void sendMissing(uint16_t base, uint8_t n, uint32_t have) {
  int last = -1;
  for (int i = 0; i < n; i++) if (!((have >> i) & 1)) last = i;
  for (int i = 0; i < n; i++)
    if (!((have >> i) & 1)) sendData(base + i, i == last);
}

// returns 0 = receiver confirmed full image OK, <0 = failure
static int sendImage() {
  pktCount = (imgSize + MAX_PAYLOAD - 1) / MAX_PAYLOAD;
  imgId++;
  uint32_t t0 = millis();
  frame_t f;

  Serial.printf("Sending image id=%u: %lu bytes, %u packets\n",
                imgId, (unsigned long)imgSize, pktCount);

  // ---- handshake: SYN (size, count, crc32) -> SYN|ACK ----
  uint8_t syn[10];
  put32(syn, imgSize);
  syn[4] = pktCount >> 8;
  syn[5] = pktCount & 0xFF;
  put32(syn + 6, crc32(img, imgSize));
  bool ok = false;
  for (int t = 0; t < 10 && !ok; t++) {
    sendFrame(F_SYN, imgId, 0, syn, sizeof syn);
    if (waitFrame(f, ACK_TIMEOUT_MS) && f.id == imgId && f.flags == (F_SYN | F_ACK)) ok = true;
  }
  if (!ok) { Serial.println("No SYN|ACK from receiver"); return -1; }

  // ---- windows ----
  for (uint16_t base = 0; base < pktCount; base += WINDOW) {
    uint8_t n = (pktCount - base < WINDOW) ? (uint8_t)(pktCount - base) : WINDOW;
    uint32_t full = (n == 32) ? 0xFFFFFFFFu : ((1u << n) - 1);
    uint32_t have = 0;
    bool done = false;

    sendMissing(base, n, have); // first burst: everything

    for (int t = 0; t < MAX_TRIES; t++) {
      if (waitFrame(f, ACK_TIMEOUT_MS) && f.id == imgId &&
          (f.flags == F_ACK) && f.seq == base && f.len == 4) {
        have = get32(f.payload);
        if ((have & full) == full) { done = true; break; }
        sendMissing(base, n, have);
      } else {
        sendData(base + n - 1, true); // poke: resend last packet with REQ
      }
    }
    if (!done) { Serial.printf("Window at %u failed\n", base); return -2; }
    Serial.printf("  window %u/%u acked\n", base / WINDOW + 1, (pktCount + WINDOW - 1) / WINDOW);
  }

  // ---- wait for final verdict (ACK|END, payload[0] = 0 OK / 1 CRC fail) ----
  for (int t = 0; t < MAX_TRIES; ) {
    if (waitFrame(f, ACK_TIMEOUT_MS)) {
      if (f.id == imgId && f.flags == (F_ACK | F_END) && f.len == 1) {
        if (f.payload[0] == 0) {
          Serial.printf("TRANSFER COMPLETE: receiver confirmed image OK (%lu bytes, %.1f s)\n",
                        (unsigned long)imgSize, (millis() - t0) / 1000.0);
          return 0;
        }
        Serial.println("Receiver reports CRC32 MISMATCH");
        return -3;
      }
      // some other frame (e.g. a late window ACK): keep waiting without burning a try
    } else {
      t++;
      sendData(pktCount - 1, true); // re-poke so receiver resends the verdict
    }
  }
  Serial.println("No final confirmation from receiver");
  return -4;
}

// ---------- example battery text transfer ----------
static bool sendBattery() {
  const size_t length = sizeof(TEST_BATTERY) - 1;
  uint16_t seq = 0;
  for (size_t offset = 0; offset < length; ++seq) {
    size_t remaining = length - offset;
    uint8_t len = remaining > MAX_PAYLOAD ? MAX_PAYLOAD : (uint8_t)remaining;
    uint8_t flags = F_TEXT;
    if (offset + len == length) flags |= F_END;
    bool acknowledged = false;
    for (int attempt = 0; attempt < MAX_TRIES && !acknowledged; ++attempt) {
      sendFrame(flags, 0, seq, (const uint8_t *)TEST_BATTERY + offset, len);
      uint32_t started = millis();
      for (;;) {
        uint32_t elapsed = millis() - started;
        if (elapsed >= ACK_TIMEOUT_MS) break;
        frame_t f;
        if (!waitFrame(f, ACK_TIMEOUT_MS - elapsed)) break;
        if (f.flags == (F_TEXT | F_ACK) && f.id == 0 && f.seq == seq && f.len == 0) {
          acknowledged = true;
          break;
        }
      }
    }
    if (!acknowledged) {
      Serial.printf("Battery report failed: no text ACK for chunk %u\n", seq);
      return false;
    }
    offset += len;
  }
  Serial.println("Battery report confirmed by receiver: 3.3 V (3300 mV)");
  return true;
}

// ---------- embedded JPEG test image ----------
static void makeTestImage() {
  imgSize = sizeof(TEST_IMAGE_JPEG);
  img = (uint8_t *)malloc(imgSize);
  if (!img) { Serial.println("alloc failed"); while (1) delay(1000); }
  memcpy(img, TEST_IMAGE_JPEG, imgSize);
  Serial.printf("Embedded JPEG ready: %lu bytes, CRC32=%08lX\n",
                (unsigned long)imgSize, (unsigned long)crc32(img, imgSize));
}

// ---------- load an image pushed from the PC over USB serial ----------
static bool loadFromPC(uint32_t n) {
  if (n == 0 || n > MAX_IMAGE_SIZE) { Serial.println("ERR bad size"); return false; }
  // Free previous buffer first so a large image needs only one allocation.
  // Internal RAM is sufficient for this test; PSRAM is not required.
  if (img) { free(img); img = nullptr; }
  imgSize = 0;
  img = (uint8_t *)malloc(n);
  if (!img) {
    Serial.printf("ERR alloc (%lu bytes); reduce the input size\n", (unsigned long)n);
    return false;
  }
  Serial.println("OK_SEND"); // PC waits for this before streaming bytes
  Serial.setTimeout(20000);
  size_t got = Serial.readBytes(img, n);
  if (got != n) {
    Serial.printf("ERR got %lu of %lu bytes\n", (unsigned long)got, (unsigned long)n);
    free(img);
    img = nullptr;
    return false;
  }
  imgSize = n;
  Serial.printf("LOADED %lu bytes, CRC32=%08lX\n", (unsigned long)n, (unsigned long)crc32(img, n));
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(AUX_PIN, INPUT);
  pinMode(M0_PIN, OUTPUT);
  pinMode(M1_PIN, OUTPUT);
  digitalWrite(M0_PIN, LOW);   // M0=M1=LOW: normal (transparent) mode
  digitalWrite(M1_PIN, LOW);
  delay(100);
  LoRaSerial.setRxBufferSize(2048);
  LoRaSerial.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);  // match E32 module UART setting
  delay(500);
  radioReady = configureRadio();
  if (!radioReady) {
    Serial.println("E32 configuration failed; check power/wiring/mode pins, then reset to retry.");
    return;
  }
  Serial.println("Sender ready");
  Serial.println("ESP32-S3 JPEG test sender (no PSRAM required)");
  makeTestImage();
  Serial.println("Wait for PAIRED, then type s for photo + 3.3 V battery, or b for battery only.");
}

void loop() {
  if (!radioReady) { delay(100); return; }

  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line == "s" || line == "S") {
      if (img) sendPending = true; // resend current image
    } else if (line == "b" || line == "B") {
      batteryPending = true;
    } else if (line == "PING") {
      Serial.printf("PONG %d\n", paired ? 1 : 0);
    } else if (line.startsWith("SEND ")) {
      uint32_t n = line.substring(5).toInt();
      if (paired && loadFromPC(n)) sendPending = true;
    }
  }

  if (!paired) { tryPair(); return; }

  if (sendPending) {
    sendPending = false;
    if (sendImage() != 0) {
      paired = false;   // link problem: re-pair before trying again
      Serial.println("Transfer failed; will re-pair");
    } else {
      batteryPending = true;
    }
  }
  if (paired && batteryPending) {
    batteryPending = false;
    sendBattery();
  }
}
