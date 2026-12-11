// SafeWear chest node: nRF52840 Pro Micro + Ra-02 (SX1278) + MPU6050 + SOS
// button (P1.11 to GND) + buzzer (P1.06 via C1815) + LED (P0.15).
// Ported from firmware/node/src/main.c and transport.c (STM32): same 5 s
// snapshot window, 50 Hz IMU features, fall/SOS logic, journal record, event
// priority (<=3 transmissions), latest-only snapshot and 99x airtime off-time.
// The core logic is firmware/node/src/node_core.c compiled unchanged.
// HR/SpO2 come from the wrist board over BLE advertising (wrist_ble.h).
// Battery voltage is not measured (no verified divider): always 65535.
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>
#include <nrf_gpio.h>
#include <RadioLib.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <math.h>
#include <string.h>
extern "C" {
#include "node_core.h"
}
#include "wrist_ble.h"

using namespace Adafruit_LittleFS_Namespace;

static const uint32_t LORA_SCK = NRF_GPIO_PIN_MAP(0, 8);
static const uint32_t LORA_MISO = NRF_GPIO_PIN_MAP(0, 17);
static const uint32_t LORA_MOSI = NRF_GPIO_PIN_MAP(0, 6);
static const uint32_t LORA_NSS = NRF_GPIO_PIN_MAP(0, 20);
static const uint32_t LORA_RST = NRF_GPIO_PIN_MAP(0, 24);
static const uint32_t LORA_DIO0 = NRF_GPIO_PIN_MAP(1, 0);
static const uint32_t I2C_SDA = NRF_GPIO_PIN_MAP(0, 11);
static const uint32_t I2C_SCL = NRF_GPIO_PIN_MAP(0, 22);
static const uint32_t SOS_PIN = NRF_GPIO_PIN_MAP(1, 11);
static const uint32_t VCC_CTRL = NRF_GPIO_PIN_MAP(0, 13);
static const uint32_t BUZZER = NRF_GPIO_PIN_MAP(1, 6);
static const uint32_t LED = NRF_GPIO_PIN_MAP(0, 15);
static const uint8_t MPU_ADDR = 0x68;

// ---------------------------------------------------------------- RadioLib HAL
class NrfBitBangHal : public RadioLibHal {
 public:
  NrfBitBangHal() : RadioLibHal(0, 1, 0, 1, 2, 3) {}
  // Module::init() only calls hal->init(); configure SPI pins here (otherwise
  // the first begin() reads garbage and returns -2).
  void init() override { spiBegin(); }
  void pinMode(uint32_t pin, uint32_t mode) override {
    if (pin == RADIOLIB_NC) return;
    if (mode == 1) nrf_gpio_cfg_output(pin); else nrf_gpio_cfg_input(pin, NRF_GPIO_PIN_NOPULL);
  }
  void digitalWrite(uint32_t pin, uint32_t value) override {
    if (pin == RADIOLIB_NC) return;
    value ? nrf_gpio_pin_set(pin) : nrf_gpio_pin_clear(pin);
  }
  uint32_t digitalRead(uint32_t pin) override { return pin == RADIOLIB_NC ? 0 : nrf_gpio_pin_read(pin); }
  void attachInterrupt(uint32_t, void (*)(void), uint32_t) override {}
  void detachInterrupt(uint32_t) override {}
  void delay(RadioLibTime_t ms) override { ::delay(ms); }
  void delayMicroseconds(RadioLibTime_t us) override { ::delayMicroseconds(us); }
  RadioLibTime_t millis() override { return ::millis(); }
  RadioLibTime_t micros() override { return ::micros(); }
  long pulseIn(uint32_t, uint32_t, RadioLibTime_t) override { return 0; }
  void spiBegin() override {
    nrf_gpio_cfg_output(LORA_SCK); nrf_gpio_pin_clear(LORA_SCK);
    nrf_gpio_cfg_output(LORA_MOSI); nrf_gpio_pin_clear(LORA_MOSI);
    nrf_gpio_cfg_input(LORA_MISO, NRF_GPIO_PIN_NOPULL);
  }
  void spiBeginTransaction() override {}
  void spiTransfer(uint8_t *out, size_t len, uint8_t *in) override {
    for (size_t n = 0; n < len; n++) {
      uint8_t o = out ? out[n] : 0, r = 0;
      for (int i = 7; i >= 0; i--) {
        (o >> i) & 1 ? nrf_gpio_pin_set(LORA_MOSI) : nrf_gpio_pin_clear(LORA_MOSI);
        ::delayMicroseconds(1);
        nrf_gpio_pin_set(LORA_SCK);
        r = (r << 1) | (nrf_gpio_pin_read(LORA_MISO) ? 1 : 0);
        ::delayMicroseconds(1);
        nrf_gpio_pin_clear(LORA_SCK);
      }
      if (in) in[n] = r;
    }
  }
  void spiEndTransaction() override {}
  void spiEnd() override {}
};
static NrfBitBangHal hal;
static SX1278 radio(new Module(&hal, LORA_NSS, LORA_DIO0, LORA_RST, RADIOLIB_NC));

// ---------------------------------------------------------------- bit-banged I2C (MPU6050)
static void odCfg(uint32_t pin) {
  nrf_gpio_cfg(pin, NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_CONNECT, NRF_GPIO_PIN_NOPULL,
               NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
  nrf_gpio_pin_set(pin);
}
static inline void i2cDelay() { delayMicroseconds(3); }
static inline void sda(bool v) { v ? nrf_gpio_pin_set(I2C_SDA) : nrf_gpio_pin_clear(I2C_SDA); }
static inline bool sclRelease() {
  nrf_gpio_pin_set(I2C_SCL);
  for (int i = 0; i < 1000; i++) {
    if (nrf_gpio_pin_read(I2C_SCL)) return true;
    delayMicroseconds(1);
  }
  return false;
}
static inline void sclLow() { nrf_gpio_pin_clear(I2C_SCL); }
static void i2cStart() { sda(1); sclRelease(); i2cDelay(); sda(0); i2cDelay(); sclLow(); i2cDelay(); }
static void i2cStop() { sda(0); i2cDelay(); sclRelease(); i2cDelay(); sda(1); i2cDelay(); }
static bool i2cWrite(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    sda((b >> i) & 1);
    i2cDelay();
    if (!sclRelease()) return false;
    i2cDelay();
    sclLow();
  }
  sda(1);
  i2cDelay();
  if (!sclRelease()) return false;
  i2cDelay();
  bool ack = !nrf_gpio_pin_read(I2C_SDA);
  sclLow();
  i2cDelay();
  return ack;
}
static uint8_t i2cRead(bool ack) {
  uint8_t b = 0;
  sda(1);
  for (int i = 0; i < 8; i++) {
    i2cDelay(); sclRelease(); i2cDelay();
    b = (b << 1) | (nrf_gpio_pin_read(I2C_SDA) ? 1 : 0);
    sclLow();
  }
  sda(!ack); i2cDelay(); sclRelease(); i2cDelay(); sclLow(); sda(1); i2cDelay();
  return b;
}
static bool i2cWriteReg(uint8_t reg, uint8_t v) {
  i2cStart();
  bool ok = i2cWrite(MPU_ADDR << 1) && i2cWrite(reg) && i2cWrite(v);
  i2cStop();
  return ok;
}
static bool i2cReadRegs(uint8_t reg, uint8_t *d, int n) {
  i2cStart();
  if (!i2cWrite(MPU_ADDR << 1) || !i2cWrite(reg)) { i2cStop(); return false; }
  i2cStart();
  if (!i2cWrite((MPU_ADDR << 1) | 1)) { i2cStop(); return false; }
  for (int i = 0; i < n; i++) d[i] = i2cRead(i < n - 1);
  i2cStop();
  return true;
}
static void i2cRecover() {  // clock out a stuck slave, then STOP
  sda(1);
  for (int i = 0; i < 9; i++) { sclLow(); i2cDelay(); sclRelease(); i2cDelay(); }
  i2cStop();
}

// ---------------------------------------------------------------- IMU (same config as node)
static bool imuOk = false;
static uint32_t imuRetry = 0;
static bool imuConfigure() {
  uint8_t id = 0;
  // 0x68 MPU-6050; 0x70/0x71/0x73/0x74 MPU-6500 family sold as GY-521 "MPU6050"
  // (0x74 seen on the chest module 2026-12-07). Registers used below match.
  if (!i2cReadRegs(0x75, &id, 1)) return false;
  if ((id & 0x7E) != 0x68 && id != 0x70 && id != 0x71 && id != 0x73 && id != 0x74) return false;
  return i2cWriteReg(0x6B, 0x01) &&  // PLL, wake
         i2cWriteReg(0x1A, 0x04) &&  // DLPF ~21 Hz
         i2cWriteReg(0x19, 19) &&    // 1 kHz / 20 = 50 Hz
         i2cWriteReg(0x1C, 0x10) &&  // +-8 g, 4096 LSB/g
         i2cWriteReg(0x1B, 0x10);    // gyro +-1000 dps, 32.8 LSB/dps (raw stream only)
}
static int16_t gyroRaw[3] = {0, 0, 0};
static bool imuRead(float *x, float *y, float *z, uint32_t now) {
  if (!imuOk) {
    if (now - imuRetry < 1000) return false;
    imuRetry = now;
    i2cRecover();
    imuOk = imuConfigure();
    if (!imuOk) return false;
  }
  uint8_t raw[14];  // accel 0x3B..40, temperature 0x41..42 (unused), gyro 0x43..48
  if (!i2cReadRegs(0x3B, raw, 14)) { imuOk = false; imuRetry = now; return false; }
  for (int i = 0; i < 3; i++) gyroRaw[i] = (int16_t)((uint16_t)raw[8 + 2 * i] << 8 | raw[9 + 2 * i]);
  *x = (int16_t)((uint16_t)raw[0] << 8 | raw[1]) / 4096.0f;
  *y = (int16_t)((uint16_t)raw[2] << 8 | raw[3]) / 4096.0f;
  *z = (int16_t)((uint16_t)raw[4] << 8 | raw[5]) / 4096.0f;
  return true;
}

// ---------------------------------------------------------------- journal (LittleFS)
static const char *JOURNAL_PATH = "/sw_journal.bin";
static uint32_t journalGeneration = 0;
static void journalLoad(sw_persistent *s) {
  memset(s, 0, sizeof(*s));
  File f(InternalFS);
  uint8_t rec[32];
  if (f.open(JOURNAL_PATH, FILE_O_READ)) {
    if (f.read(rec, 32) == 32) {
      sw_persistent c;
      if (sw_journal_decode(rec, &c)) { *s = c; journalGeneration = c.generation; }
    }
    f.close();
  }
}
static bool journalStore(sw_persistent *s) {
  sw_persistent c = *s;
  c.generation = journalGeneration + 1;
  uint8_t rec[32], back[32];
  sw_journal_encode(rec, &c);
  File f(InternalFS);
  if (!f.open(JOURNAL_PATH, FILE_O_WRITE)) return false;
  f.seek(0);
  bool ok = f.write(rec, 32) == 32;
  f.close();
  if (!ok || !f.open(JOURNAL_PATH, FILE_O_READ)) return false;
  ok = f.read(back, 32) == 32 && memcmp(rec, back, 32) == 0;
  f.close();
  if (ok) { *s = c; journalGeneration = c.generation; }
  return ok;
}

// ---------------------------------------------------------------- wrist data via BLE
struct WristState {
  uint32_t rxMs;
  uint16_t seq, hr, spo2, hrAge, spo2Age, lost;
  uint16_t minHr, minSpo2;        // wrist 1-minute summary (25-byte payload), 65535 = none
  uint8_t minHrAge, minSpo2Age;   // seconds since that minute closed, 255 = none
  uint8_t flags;
  int8_t rssi;
};
static WristState wrist = {};
static uint32_t wristPackets = 0;
static uint16_t wristLostAtLastSnapshot = 0;
static uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static void scanCallback(ble_gap_evt_adv_report_t *report) {
  uint8_t m[32];
  uint8_t len = Bluefruit.Scanner.parseReportByType(report, BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA, m, sizeof(m));
  bool v2 = len >= WRIST_ADV_LEN;  // 25-byte payload carries the 1-minute summary
  if (len >= WRIST_ADV_LEN_V1 && m[0] == 0xFF && m[1] == 0xFF && m[2] == 'H' && m[3] == WRIST_ADV_VERSION) {
    WristState w;
    w.rxMs = millis();
    w.seq = get16(m + 4);
    w.hr = get16(m + 6);
    w.spo2 = get16(m + 8);
    w.hrAge = get16(m + 10);
    w.spo2Age = get16(m + 12);
    w.flags = m[14];
    w.lost = get16(m + 15);
    w.minHr = v2 ? get16(m + 19) : 65535;
    w.minSpo2 = v2 ? get16(m + 21) : 65535;
    w.minHrAge = v2 ? m[23] : 255;
    w.minSpo2Age = v2 ? m[24] : 255;
    w.rssi = report->rssi;
    taskENTER_CRITICAL();
    wrist = w;
    wristPackets++;
    taskEXIT_CRITICAL();
  }
  Bluefruit.Scanner.resume();
}
static WristState wristSnapshot() {
  taskENTER_CRITICAL();
  WristState w = wrist;
  taskEXIT_CRITICAL();
  return w;
}

// ---------------------------------------------------------------- feedback
static uint32_t buzzerUntil = 0;
static void beepFor(uint32_t ms, uint32_t now) {
  buzzerUntil = now + ms;
  if (!buzzerUntil) buzzerUntil = 1;
  nrf_gpio_pin_set(BUZZER);
}
static void feedback(bool active, bool fault, uint32_t now) {
  if (buzzerUntil && (int32_t)(now - buzzerUntil) >= 0) { buzzerUntil = 0; nrf_gpio_pin_clear(BUZZER); }
  // Demo build (user 2026-12-11): a latched alarm keeps sounding (0.5 s on / 0.5 s off)
  // until the wearer clears it with the 5 s button hold.
  if (!buzzerUntil) ((active && (now / 500) % 2 == 0) ? nrf_gpio_pin_set(BUZZER) : nrf_gpio_pin_clear(BUZZER));
  bool led;
  if (active) led = (now / 250) % 2;          // alarm: 2 Hz blink
  else if (fault) led = (now % 2000) < 100;   // fault: short blip every 2 s
  else led = (now % 5000) < 30;               // OK: tiny blip every 5 s
  led ? nrf_gpio_pin_set(LED) : nrf_gpio_pin_clear(LED);
}

// ---------------------------------------------------------------- transport (port of node transport.c)
static uint8_t snapshotFrame[70];
static bool snapshotPending = false;
struct PendingEvent { uint8_t bytes[20]; uint8_t attempts; };
static PendingEvent events[2];
static uint8_t eventCount = 0;
static bool healthy = false, transmitting = false, sendingEvent = false;
static uint32_t eligibleMs = 0, txStart = 0, retryMs = 0;
static uint16_t currentLength = 0;
static uint32_t sequence = 0;
static uint32_t txOk = 0, txFail = 0;
static int16_t lastRadioStatus = 0;

static uint32_t get32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void set16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static uint16_t ageAdd(const uint8_t *p, uint32_t delayMs) {
  uint32_t old = get16(p);
  return old == 65535 || old + delayMs >= 65535 ? 65535 : (uint16_t)(old + delayMs);
}
static bool radioInit() {
  int16_t st = radio.begin(433.92F, 500.0F, 7, 5, 0x12, 7, 8, 0);
  if (st == RADIOLIB_ERR_NONE) st = radio.explicitHeader();
  if (st == RADIOLIB_ERR_NONE) st = radio.setCRC(true);
  lastRadioStatus = st;
  return st == RADIOLIB_ERR_NONE;
}
static void transportInit(uint32_t now) {
  healthy = radioInit();
  retryMs = now;
  eligibleMs = now + 3200;  // protocol boot cooldown
}
static void transportSnapshot(const uint8_t f[70]) {
  memcpy(snapshotFrame, f, 70);
  snapshotPending = true;
}
static bool transportEvent(const uint8_t f[20]) {
  if (eventCount == 2) return false;
  memcpy(events[eventCount].bytes, f, 20);
  events[eventCount].attempts = 0;
  ++eventCount;
  return true;
}
static bool startSend(const uint8_t *data, uint16_t length, uint32_t now) {
  currentLength = length;
  txStart = now;
  int16_t st = radio.startTransmit(data, length);
  lastRadioStatus = st;
  return st == RADIOLIB_ERR_NONE;
}
static void sentOrTimedOut(uint32_t now, bool success) {
  radio.finishTransmit();  // standby + clear IRQ before the off-time
  uint32_t elapsed = now - txStart;
  uint32_t minimumOff = currentLength == 20 ? 1401 : 3175;
  uint32_t off = elapsed * 99;
  eligibleMs = now + (off > minimumOff ? off : minimumOff);
  transmitting = false;
  if (success) txOk++; else txFail++;
  if (sendingEvent && eventCount) {
    if (++events[0].attempts >= 3) {
      if (eventCount == 2) events[0] = events[1];
      --eventCount;
    }
  }
  if (!success) { healthy = false; retryMs = now; }
}
static void transportService(uint32_t now, bool durable) {
  if (transmitting) {
    bool complete = nrf_gpio_pin_read(LORA_DIO0) ||
                    (radio.getIRQFlags() & RADIOLIB_SX127X_CLEAR_IRQ_FLAG_TX_DONE);
    if (complete) sentOrTimedOut(now, true);
    else if (now - txStart >= 100) sentOrTimedOut(now, false);
    return;
  }
  if (!healthy && now - retryMs >= 1000) { retryMs = now; healthy = radioInit(); }
  if (!healthy || !durable || (int32_t)(now - eligibleMs) < 0) return;
  if (eventCount) {
    sendingEvent = true;
    transmitting = startSend(events[0].bytes, 20, now);
  } else {
    if (snapshotPending && now - get32(snapshotFrame + 12) > 2000) snapshotPending = false;
    if (!snapshotPending) return;
    uint32_t age = now - get32(snapshotFrame + 12);
    uint8_t f[70];
    memcpy(f, snapshotFrame, 70);
    uint32_t seq = ++sequence;
    for (int i = 0; i < 4; i++) f[8 + i] = (seq >> (8 * i)) & 0xFF;
    set16(f + 24, ageAdd(snapshotFrame + 24, age));
    set16(f + 26, ageAdd(snapshotFrame + 26, age));
    set16(f + 68, sw_crc16(f, 68));
    sendingEvent = false;
    transmitting = startSend(f, 70, now);
    if (transmitting) snapshotPending = false;
  }
  if (!transmitting) {
    radio.standby();
    eligibleMs = now + 9900;
    healthy = false;
    retryMs = now;
  }
}

// ---------------------------------------------------------------- node logic (port of node main.c)
static sw_persistent persistent;
static sw_features features;
static sw_button button;
// Demo build: while a FALL/VITAL alarm is latched, a 5 s hold clears it locally and a
// 1-5 s press escalates to MANUAL_SOS on release. The shared core escalates at 1 s while
// still held, which made its 5 s clear unreachable from a fall. Idle/SOS: core unchanged.
static uint8_t demoFallButton(uint8_t action, uint32_t now) {
  static bool wasPressed = false, armed = false, done = false;
  const uint8_t k = persistent.kind;
  const bool pressed = button.stable;
  uint8_t out = action;
  if (k == SW_FALL_SUSPECT || k == SW_VITAL_ALERT) {
    if (action == SW_MANUAL_SOS) out = 0;  // deferred to release
    const uint32_t held = now - button.pressed_since;
    if (!pressed) {
      if (wasPressed && armed && !done && held >= 1000) out = SW_MANUAL_SOS;
      armed = true;  // a press counts only if it began after the alarm
      done = false;
    } else if (armed && !done && held >= 5000) {
      out = SW_LOCAL_CLEAR;
      done = true;
    }
  } else {
    armed = false;
    done = false;
  }
  wasPressed = pressed;
  return out;
}
static uint32_t journalRetry = 0;
static bool identityDurable = false, journalDirty = false, eventQueueFault = false;

static void persistTransition(uint32_t now) {
  journalDirty = !journalStore(&persistent);
  if (!journalDirty) identityDurable = true;
  journalRetry = now;
}
static uint32_t lastFallMs = 0;
static void eventTransition(uint8_t code, uint8_t reason, uint32_t now) {
  sw_header header = {SAFEWEAR_NODE_ID, persistent.boot_counter, 0, now};
  if (code == SW_LOCAL_CLEAR) {
    if (!persistent.kind) return;
    header.boot_id = persistent.active_boot;
    header.sequence = persistent.active_sequence;
    persistent.kind = 0;
    persistent.reason = 0;
    persistent.active_boot = persistent.active_sequence = 0;
  } else {
    if (persistent.kind == SW_MANUAL_SOS || persistent.kind == code) return;
    if (code == SW_FALL_SUSPECT) lastFallMs = now ? now : 1;
    header.sequence = ++sequence;
    persistent.kind = code;
    persistent.reason = reason;
    persistent.active_boot = header.boot_id;
    persistent.active_sequence = header.sequence;
  }
  beepFor(persistent.kind ? 600 : 120, now);  // local feedback before the flash write
  persistTransition(now);
  uint8_t encoded[20];
  sw_encode_event(encoded, &header, code, reason);
  if (!transportEvent(encoded)) eventQueueFault = true;
  Serial.printf("EVENT %s seq=%lu journal=%s\n",
                code == SW_LOCAL_CLEAR ? "LOCAL_CLEAR" : code == SW_MANUAL_SOS ? "MANUAL_SOS"
                : code == SW_VITAL_ALERT ? "VITAL_ALERT" : "FALL_SUSPECT",
                (unsigned long)header.sequence, journalDirty ? "FAILED" : "ok");
}
// ---------------------------------------------------------------- vital fusion (2026-12-11)
// Wrist 1-minute HR/SpO2 summary + chest IMU. Thresholds: SpO2 < 90 % (hypoxemia; watch 90-94), severe < 85 %,
// HR < 50 or > 120 bpm, matching the wrist OLED alert. "Still": std of |a| over a 5 s window
// < 0.05 g (chest dataset 2026-11/12: stand/sit/lie medians 0.016-0.020 g, walk p5 0.061 g);
// still minute = >= 8 of the last 12 windows still.
//  - after a FALL_SUSPECT (<= 180 s): SpO2 < 92 % or abnormal HR escalates to VITAL_ALERT;
//  - still: severe SpO2 at once, or SpO2 < 90 / abnormal HR in 2 consecutive minutes -> VITAL_ALERT;
//  - moving: a low reading is treated as a likely motion artifact (logged, no alarm).
// reason bits for VITAL_ALERT: bit0 threshold, bit2 SpO2 low, bit3 HR abnormal, bit4 after fall.
static const float STILL_STD_G = 0.05f;
static uint16_t stillBits = 0;   // last 12 windows, bit0 newest
static uint8_t stillWindows = 0; // windows recorded so far (max 12)
static uint32_t lastMinuteEnd = 0;
static uint8_t lowMinutes = 0;
static void noteStillness(const sw_features *f) {
  if (f->count < 200) { stillBits <<= 1; stillBits &= 0x0FFF; if (stillWindows < 12) stillWindows++; return; }
  float sd = sqrtf(fmaxf(0.0f, f->m2_norm / f->count));
  stillBits = (uint16_t)(((stillBits << 1) | (sd < STILL_STD_G ? 1U : 0U)) & 0x0FFF);
  if (stillWindows < 12) stillWindows++;
}
static uint8_t stillCount() {
  uint8_t n = 0;
  for (uint16_t b = stillBits; b; b >>= 1) n += b & 1U;
  return n;
}
static void vitalService(const WristState &w, uint32_t now) {
  if (!w.rxMs || now - w.rxMs > 5000) return;
  bool hasHr = w.minHr != 65535 && w.minHrAge != 255, hasSp = w.minSpo2 != 65535 && w.minSpo2Age != 255;
  if (!hasHr && !hasSp) return;
  uint8_t age = hasHr ? w.minHrAge : w.minSpo2Age;
  if (hasHr && hasSp && w.minSpo2Age < age) age = w.minSpo2Age;
  uint32_t minuteEnd = w.rxMs - (uint32_t)age * 1000U;
  if (lastMinuteEnd && (int32_t)(minuteEnd - lastMinuteEnd) < 30000) return;  // same minute
  lastMinuteEnd = minuteEnd;
  bool spLow = hasSp && w.minSpo2 < 9000, spSevere = hasSp && w.minSpo2 < 8500;
  bool spAfterFall = hasSp && w.minSpo2 < 9200;
  bool hrAbn = hasHr && (w.minHr < 500 || w.minHr > 1200);
  uint8_t still = stillCount();
  bool isStill = stillWindows >= 12 && still >= 8;
  bool afterFall = lastFallMs && now - lastFallMs <= 180000U;
  uint8_t reason = 0;
  if (afterFall && (spAfterFall || hrAbn)) {
    reason = 0x01 | 0x10 | (spAfterFall ? 0x04 : 0) | (hrAbn ? 0x08 : 0);
  } else if (isStill && (spLow || hrAbn)) {
    lowMinutes++;
    if (spSevere || lowMinutes >= 2) reason = 0x01 | (spLow ? 0x04 : 0) | (hrAbn ? 0x08 : 0);
  } else {
    lowMinutes = 0;
  }
  Serial.printf("VITAL minute hr=%u spo2=%u still=%u/12 fall=%s low_minutes=%u -> %s\n",
                hasHr ? w.minHr / 10 : 0, hasSp ? w.minSpo2 / 100 : 0, still, afterFall ? "recent" : "no",
                lowMinutes, reason ? "VITAL_ALERT" : ((spLow || hrAbn) ? "ignored (moving)" : "normal"));
  if (reason && persistent.kind != SW_MANUAL_SOS && persistent.kind != SW_VITAL_ALERT) {
    eventTransition(SW_VITAL_ALERT, reason, now);
    lowMinutes = 0;
  }
}

static void makeSnapshot(uint32_t now) {
  sw_snapshot s;
  memset(&s, 0, sizeof(s));
  s.header = (sw_header){SAFEWEAR_NODE_ID, persistent.boot_counter, 0, now};
  WristState w = wristSnapshot();
  bool seen = w.rxMs && now - w.rxMs <= 5000;
  uint32_t since = now - w.rxMs;
  uint32_t hrAge = (uint32_t)w.hrAge + since, spo2Age = (uint32_t)w.spo2Age + since;
  // The wrist sends what its OLED shows (live, held or 1-minute summary) with the true age;
  // forward it like SpO2 so the web matches the wrist.
  bool hrOk = seen && (w.flags & WRIST_HR_VALID) && w.hrAge != 65535 && hrAge <= 65000;
  // The wrist holds its last qualified SpO2 for up to 60 s with its true age;
  // forward it while the age still fits the u16 field (60 s + 5 s BLE slack).
  bool spo2Ok = seen && (w.flags & WRIST_SPO2_VALID) && w.spo2Age != 65535 && spo2Age <= 65000;
  s.hr = hrOk ? w.hr : SW_UNKNOWN;
  s.spo2 = spo2Ok ? w.spo2 : SW_UNKNOWN;
  s.hr_age = hrOk ? (uint16_t)hrAge : SW_UNKNOWN;
  s.spo2_age = spo2Ok ? (uint16_t)spo2Age : SW_UNKNOWN;
  s.battery_mv = SW_UNKNOWN;  // not measured: no verified divider
  uint16_t lostDelta = 0;
  if (seen) {
    lostDelta = (uint16_t)(w.lost - wristLostAtLastSnapshot);
    wristLostAtLastSnapshot = w.lost;
  }
  noteStillness(&features);
  s.imu_count = features.count;
  s.lost_imu = features.lost;
  s.lost_ppg = lostDelta;
  if (sw_features_finish(&features, s.features)) s.flags |= SW_IMU_VALID;
  if (hrOk) s.flags |= SW_HR_VALID;
  if (spo2Ok) s.flags |= SW_SPO2_VALID;
  if (!seen || (w.flags & WRIST_PPG_FAULT)) s.flags |= SW_PPG_FAULT;
  if (!seen || (w.flags & WRIST_SENSOR_GAP) || lostDelta || features.gap || features.lost) s.flags |= SW_SENSOR_GAP;
  if (persistent.kind) {
    s.flags |= SW_SOS_ACTIVE;
    if (persistent.kind == SW_FALL_SUSPECT) s.flags |= SW_FALL_ACTIVE;
    if (persistent.kind == SW_VITAL_ALERT) s.flags |= SW_VITAL_ACTIVE;
    s.active_boot = persistent.active_boot;
    s.active_sequence = persistent.active_sequence;
  }
  uint8_t encoded[70];
  sw_encode_snapshot(encoded, &s);
  transportSnapshot(encoded);
  char hrText[12] = "-", spo2Text[8] = "-";
  if (hrOk) snprintf(hrText, sizeof(hrText), "%u.%u", s.hr / 10, s.hr % 10);
  if (spo2Ok) snprintf(spo2Text, sizeof(spo2Text), "%u", s.spo2 / 100);
  Serial.printf("SNAP flags=0x%03X hr=%s spo2=%s imu=%u lost_imu=%u wrist=%s rssi=%d pkts=%lu | radio %s ok=%lu fail=%lu st=%d\n",
                s.flags, hrText, spo2Text, s.imu_count, s.lost_imu, seen ? "seen" : "MISSING", seen ? w.rssi : 0,
                (unsigned long)wristPackets, healthy ? "ok" : "DOWN", (unsigned long)txOk, (unsigned long)txFail,
                lastRadioStatus);
}

static uint32_t nextImu, nextWindow;

// Debug raw IMU stream for offline data collection (docs/ml-data.md): off by
// default; host sends 'r' to start, 's' to stop. Line: "I <ms> <ax> <ay> <az> <gx> <gy> <gz>"
// with raw MPU6050 counts at 4096 LSB/g and 32.8 LSB/dps. Never blocks the loop: a line that
// does not fit the USB FIFO is dropped and counted.
static bool rawStream = false;
static uint32_t rawDropped = 0;
static void mlPrintHistory();
static void serviceSerialCommands() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'r') { rawStream = true; rawDropped = 0; Serial.println("RAW on 4096"); }
    else if (c == 's') { rawStream = false; Serial.printf("RAW off dropped=%lu\n", (unsigned long)rawDropped); }
    else if (c == 'h') mlPrintHistory();
  }
  if (rawStream && !Serial) rawStream = false;  // host closed the port
}
static void streamRaw(float x, float y, float z, uint32_t now) {
  if (!rawStream) return;
  char line[72];
  int n = snprintf(line, sizeof(line), "I %lu %d %d %d %d %d %d\n", (unsigned long)now, (int)lroundf(x * 4096.0f),
                   (int)lroundf(y * 4096.0f), (int)lroundf(z * 4096.0f), gyroRaw[0], gyroRaw[1], gyroRaw[2]);
  if (n > 0 && Serial.availableForWrite() >= n) Serial.write((const uint8_t *)line, n);
  else rawDropped++;
}

// ---------------------------------------------------------------- on-board ML fall detector
// Every 1 s the last 5 s of IMU samples go through the same schema-1 features as the LoRa
// snapshot, then the upright features and the random forest in fall_model.h
// (tools/export_fall_model_c.py). 2 consecutive windows with >= 10/15 trees voting fall and a
// tilt >= 70 deg -> FALL_SUSPECT event (mlFallService).
#include "fall_model.h"
static const double ML_UP[3] = {-0.0927778, -0.0458843, 0.9647808};  // new chest unit calibration 2026-12-11
// 10/15 x2 (was 11/15 x3, which missed the user's first real fall on 2026-12-11): same 18/18 first-impact
// recall in leave-one-session-out replay, false triggers 2.9/h vs 1.7/h, median delay 2.3 s vs 3.3 s.
static const uint8_t ML_NEED_VOTES = 10, ML_CONSECUTIVE = 2;
// Posture gate (2026-12-11, after 10/15 x2 alarmed twice while running with 14/15 votes): a window only
// counts if the body tilted >= 70 deg from upright (max over 0.5 s means in the 5 s window). In all
// recorded sessions run max 57 deg, jump p95 63, walk/stumble/sit_hard <= 72; fall windows p5 88 deg.
static const float ML_MIN_TILT_DEG = 70.0f;
static float mlLastTilt = 0;
// RAM log of episodes with any window >= 6 votes (lost on power off); 'h' on USB serial prints it.
struct MlEpisode { uint32_t startMs; uint8_t maxVotes, maxStreak, windows, maxTilt; bool alarm; };
static MlEpisode mlHist[32];
static uint8_t mlHistN = 0, mlHistNext = 0;
static bool mlEpisodeOpen = false;
static void mlNote(int votes, uint8_t streak, bool alarm, uint32_t now) {
  if (votes < 6) { mlEpisodeOpen = false; return; }
  if (!mlEpisodeOpen) {
    mlEpisodeOpen = true;
    mlHist[mlHistNext] = {now, 0, 0, 0, 0, false};
    mlHistNext = (mlHistNext + 1) % 32;
    if (mlHistN < 32) mlHistN++;
  }
  MlEpisode &e = mlHist[(mlHistNext + 31) % 32];
  if (votes > e.maxVotes) e.maxVotes = (uint8_t)votes;
  if (streak > e.maxStreak) e.maxStreak = streak;
  if (e.windows < 255) e.windows++;
  if (mlLastTilt > e.maxTilt) e.maxTilt = (uint8_t)fminf(mlLastTilt, 255.0f);
  e.alarm |= alarm;
}
static void mlPrintHistory() {
  uint32_t now = millis();
  Serial.printf("ML history: %u episodes (>=6 votes), need %u/%u x%u\n", mlHistN, ML_NEED_VOTES,
                SW_FALL_MODEL_TREES, ML_CONSECUTIVE);
  for (uint8_t k = mlHistN; k > 0; --k) {
    const MlEpisode &e = mlHist[(mlHistNext + 32 - k) % 32];
    Serial.printf("  %lus ago: max_votes=%u windows=%u max_streak=%u max_tilt=%u %s\n",
                  (unsigned long)((now - e.startMs) / 1000), e.maxVotes, e.windows, e.maxStreak, e.maxTilt,
                  e.alarm ? "ALARM" : "no alarm");
  }
}
static const uint32_t ML_STRIDE_MS = 1000;
struct MlSample { uint32_t t; float x, y, z; };
static MlSample mlRing[300];
static uint16_t mlHead = 0, mlCount = 0;
static uint8_t mlStreak = 0;
static uint32_t mlNext = 0, mlAlarms = 0;

static void mlPush(float x, float y, float z, uint32_t now) {
  mlRing[mlHead] = {now, x, y, z};
  mlHead = (mlHead + 1) % 300;
  if (mlCount < 300) mlCount++;
}

// Returns tree votes for the 5 s ending at the newest sample, or -1 if the window is invalid
// (a missed IMU read leaves a >60 ms gap, which sw_features_finish rejects).
static int mlEvaluate() {
  if (mlCount < 250) return -1;
  uint32_t last = mlRing[(mlHead + 299) % 300].t, start = last - 4980;
  sw_features wf;
  sw_features_begin(&wf, start);
  double un0 = sqrt(ML_UP[0] * ML_UP[0] + ML_UP[1] * ML_UP[1] + ML_UP[2] * ML_UP[2]);
  double cx = 0, cy = 0, cz = 0;
  uint8_t cn = 0;
  mlLastTilt = 0;
  for (uint16_t k = mlCount; k > 0; --k) {  // oldest first
    const MlSample &s = mlRing[(mlHead + 300 - k) % 300];
    if ((int32_t)(s.t - start) < 0) continue;
    sw_features_add(&wf, s.x, s.y, s.z, s.t);
    cx += s.x; cy += s.y; cz += s.z;
    if (++cn == 25) {  // 0.5 s mean -> tilt from upright
      double n = sqrt(cx * cx + cy * cy + cz * cz);
      if (n > 0) {
        double c = (cx * ML_UP[0] + cy * ML_UP[1] + cz * ML_UP[2]) / (n * un0);
        float t = (float)(acos(fmax(-1.0, fmin(1.0, c))) * 57.29577951308232);
        if (t > mlLastTilt) mlLastTilt = t;
      }
      cx = cy = cz = 0; cn = 0;
    }
  }
  int16_t q[10];
  if (!sw_features_finish(&wf, q)) return -1;
  double mx = q[0] / 1000.0, my = q[1] / 1000.0, mz = q[2] / 1000.0;
  double un = sqrt(ML_UP[0] * ML_UP[0] + ML_UP[1] * ML_UP[1] + ML_UP[2] * ML_UP[2]);
  double v = (mx * ML_UP[0] + my * ML_UP[1] + mz * ML_UP[2]) / un;
  double h = sqrt(fmax(0.0, mx * mx + my * my + mz * mz - v * v));
  float f[9] = {(float)v, (float)h, (float)(atan2(h, v) * 57.29577951308232), q[3], q[4], q[5], q[6], q[7], q[9]};
  return sw_fall_model_votes(f);
}

// Demo/product build (env chest-demo): the on-board model replaces the threshold rule as the
// FALL_SUSPECT trigger; SOS, VITAL_ALERT, journal, buzzer and LoRa events behave as in production.
static void mlFallService(uint32_t now) {
  if ((int32_t)(now - mlNext) < 0) return;
  mlNext = now + ML_STRIDE_MS;
  int votes = mlEvaluate();
  mlStreak = (votes >= ML_NEED_VOTES && mlLastTilt >= ML_MIN_TILT_DEG) ? mlStreak + 1 : 0;
  bool fire = mlStreak >= ML_CONSECUTIVE;
  mlNote(votes, mlStreak, fire && !persistent.kind, now);
  if (votes > 0) Serial.printf("ML votes=%d/%d tilt=%.0f streak=%u\n", votes, SW_FALL_MODEL_TREES, mlLastTilt, mlStreak);
  if (!fire) return;
  mlStreak = 0;
  mlEpisodeOpen = false;
  if (!persistent.kind) {
    mlAlarms++;
    Serial.printf("ML FALL #%lu -> FALL_SUSPECT\n", (unsigned long)mlAlarms);
    eventTransition(SW_FALL_SUSPECT, 0x01, now);
  }
}

void setup() {
  nrf_gpio_cfg_output(VCC_CTRL);
  nrf_gpio_pin_set(VCC_CTRL);  // 3.3 V rail for Ra-02/MPU/buzzer
  nrf_gpio_cfg_output(BUZZER);
  nrf_gpio_pin_clear(BUZZER);
  nrf_gpio_cfg_output(LED);
  nrf_gpio_pin_clear(LED);
  nrf_gpio_cfg_input(SOS_PIN, NRF_GPIO_PIN_PULLUP);
  nrf_gpio_cfg_input(LORA_DIO0, NRF_GPIO_PIN_NOPULL);
  odCfg(I2C_SDA);
  odCfg(I2C_SCL);
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);
  Serial.println("SafeWear chest node (nRF52840)");

  InternalFS.begin();
  journalLoad(&persistent);
  ++persistent.boot_counter;
  if (!persistent.boot_counter) ++persistent.boot_counter;
  delay(100);  // rail settle
  uint32_t now = millis();
  persistTransition(now);  // boot identity must be durable before any frame
  if (persistent.kind) beepFor(600, now);  // recovered active alarm
  Serial.printf("boot_id=%lu journal %s, recovered alarm kind=%u\n", (unsigned long)persistent.boot_counter,
                journalDirty ? "WRITE FAILED" : "ok", persistent.kind);

  Bluefruit.begin(0, 1);
  Bluefruit.setName("SW-CHEST");
  Bluefruit.Scanner.setRxCallback(scanCallback);
  Bluefruit.Scanner.setInterval(160, 80);
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);

  imuOk = imuConfigure();
  imuRetry = millis();
  transportInit(millis());
  Serial.printf("MPU6050 %s, LoRa %s (status %d)\n", imuOk ? "ok" : "NOT FOUND", healthy ? "ok" : "FAILED",
                lastRadioStatus);
  if (!persistent.kind) beepFor(healthy && imuOk ? 80 : 400, millis());

  now = millis();
  nextImu = now;
  nextWindow = now + 5000;
  sw_features_begin(&features, now);
}

void loop() {
  uint32_t now = millis();
  serviceSerialCommands();
  bool sosPressed = nrf_gpio_pin_read(SOS_PIN) == 0;
  static bool sosLogged = false;
  static uint32_t sosSince = 0;
  if (sosPressed != sosLogged) {  // raw pin log: helps check the button wiring
    Serial.printf("SOS pin %s (previous state lasted %lu ms)\n", sosPressed ? "PRESSED" : "released",
                  (unsigned long)(now - sosSince));
    sosLogged = sosPressed;
    sosSince = now;
  }
  uint8_t action = sw_button_update(&button, sosPressed, persistent.kind, now);
  action = demoFallButton(action, now);
  if (action) eventTransition(action, 0x02, now);
  if (journalDirty && now - journalRetry >= 1000) persistTransition(now);

  // Close the half-open window BEFORE adding a sample at its end.
  if ((int32_t)(now - nextWindow) >= 0) {
    makeSnapshot(now);
    do { nextWindow += 5000; } while ((int32_t)(now - nextWindow) >= 0);
    sw_features_begin(&features, nextWindow - 5000);
  }
  if ((int32_t)(now - nextImu) >= 0) {
    uint32_t missed = (now - nextImu) / 20;
    if (missed) sw_features_lost(&features, missed);
    nextImu += (missed + 1) * 20;
    float x, y, z;
    if (imuRead(&x, &y, &z, now)) {
      sw_features_add(&features, x, y, z, now);
      streamRaw(x, y, z, now);
      mlPush(x, y, z, now);
    } else {
      sw_features_lost(&features, 1);
    }
  }
  now = millis();
  transportService(now, identityDurable);
  WristState w = wristSnapshot();
  vitalService(w, now);
  bool wristMissing = !w.rxMs || now - w.rxMs > 5000;
  feedback(persistent.kind != 0, !imuOk || !healthy || journalDirty || eventQueueFault || wristMissing, now);
  mlFallService(millis());
  delay(1);
}
