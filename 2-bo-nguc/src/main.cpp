// ========================================================================
// TỔNG QUAN: chương trình chính của BO NGỰC (nRF52840): trung tâm xử lý
// Việc của bo ngực:
//   - đọc IMU MPU-6500 50 lần/s -> ML phát hiện ngã (Random Forest, fall_model.h);
//   - nút SOS (giữ 1 s gọi trợ giúp, giữ 5 s hủy), còi và LED báo;
//   - quét BLE nhận HR/SpO2 từ vòng tay; xét sinh hiệu bất thường (VITAL_ALERT);
//   - gửi qua LoRa 433 MHz: SNAPSHOT 70 byte mỗi 5 s, EVENT 20 byte khi có sự kiện (gửi 3 lần);
//   - lưu trạng thái cảnh báo vào flash để mất điện bật lại vẫn còn.
//
// Thứ tự các phần trong file: SPI/I2C tự viết (bit-bang) -> IMU -> nhật ký flash
// -> BLE nhận vòng tay -> còi/LED -> LoRa -> sự kiện -> sinh hiệu -> snapshot -> ML
// -> setup() và loop() ở cuối file.
// ========================================================================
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

// ---------------------------------------------------------------- HAL cho RadioLib
// ► Lớp "phần cứng" cho thư viện RadioLib: SPI tự bật/tắt chân (bit-bang) để nói chuyện với
//   module LoRa Ra-02, vì chân nối dây không trùng bộ SPI phần cứng.
class NrfBitBangHal : public RadioLibHal {
 public:
  NrfBitBangHal() : RadioLibHal(0, 1, 0, 1, 2, 3) {}
  // Module::init() chỉ gọi hal->init(); phải cấu hình chân SPI ở đây (nếu không,
  // lần begin() đầu tiên đọc ra rác và trả về -2).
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

// ---------------------------------------------------------------- I2C mềm (MPU6050)
// ► I2C tự viết (bit-bang) cho IMU: start/stop, ghi/đọc từng byte, đọc nhiều thanh ghi,
//   và i2cRecover() tạo xung clock để gỡ thiết bị bị kẹt đường SDA.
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
static void i2cRecover() {  // tạo xung clock giải phóng thiết bị bị kẹt, rồi STOP
  sda(1);
  for (int i = 0; i < 9; i++) { sclLow(); i2cDelay(); sclRelease(); i2cDelay(); }
  i2cStop();
}

// ---------------------------------------------------------------- IMU (cùng cấu hình với node)
static bool imuOk = false;
static uint32_t imuRetry = 0;
// ► Cấu hình MPU-6500: kiểm mã chip, xung nhịp PLL, lọc thông thấp 21 Hz, 50 mẫu/s,
//   thang gia tốc ±8 g, con quay ±1000 độ/s.
static bool imuConfigure() {
  uint8_t id = 0;
  // 0x68 là MPU-6050; 0x70/0x71/0x73/0x74 là họ MPU-6500 bán dưới tên GY-521 "MPU6050"
  // (0x74 thấy trên module bo ngực 2026-12-07). Các thanh ghi dùng bên dưới giống nhau.
  if (!i2cReadRegs(0x75, &id, 1)) return false;
  if ((id & 0x7E) != 0x68 && id != 0x70 && id != 0x71 && id != 0x73 && id != 0x74) return false;
  return i2cWriteReg(0x6B, 0x01) &&  // PLL, đánh thức
         i2cWriteReg(0x1A, 0x04) &&  // lọc thông thấp ~21 Hz
         i2cWriteReg(0x19, 19) &&    // 1 kHz / 20 = 50 Hz
         i2cWriteReg(0x1C, 0x10) &&  // +-8 g, 4096 LSB/g
         i2cWriteReg(0x1B, 0x10);    // con quay +-1000 dps, 32,8 LSB/dps (chỉ dùng cho luồng dữ liệu thô)
}
static int16_t gyroRaw[3] = {0, 0, 0};
// ★★★ KHU N1: ĐỌC IMU (GIA TỐC) 50 LẦN/GIÂY ★★★
// Đọc MPU-6500 qua I2C. Mẫu đi hai đường: đặc trưng gửi LoRa (KHU N3) và AI ngã (KHU N4).
// ► Đọc một mẫu gia tốc (đơn vị g). Lỗi thì đánh dấu IMU hỏng và thử cấu hình lại sau 1 s.
static bool imuRead(float *x, float *y, float *z, uint32_t now) {
  if (!imuOk) {
    if (now - imuRetry < 1000) return false;
    imuRetry = now;
    i2cRecover();
    imuOk = imuConfigure();
    if (!imuOk) return false;
  }
  uint8_t raw[14];  // gia tốc 0x3B..40, nhiệt độ 0x41..42 (không dùng), con quay 0x43..48
  if (!i2cReadRegs(0x3B, raw, 14)) { imuOk = false; imuRetry = now; return false; }
  for (int i = 0; i < 3; i++) gyroRaw[i] = (int16_t)((uint16_t)raw[8 + 2 * i] << 8 | raw[9 + 2 * i]);
  *x = (int16_t)((uint16_t)raw[0] << 8 | raw[1]) / 4096.0f;
  *y = (int16_t)((uint16_t)raw[2] << 8 | raw[3]) / 4096.0f;
  *z = (int16_t)((uint16_t)raw[4] << 8 | raw[5]) / 4096.0f;
  return true;
}

// ---------------------------------------------------------------- nhật ký trạng thái (LittleFS)
static const char *JOURNAL_PATH = "/sw_journal.bin";
static uint32_t journalGeneration = 0;
// ► Đọc nhật ký 32 byte từ flash (LittleFS) lúc khởi động: số lần khởi động, cảnh báo đang mở.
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
// ► Ghi nhật ký vào flash rồi đọc lại kiểm tra; lỗi thì thử lại sau.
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

// ---------------------------------------------------------------- dữ liệu vòng tay qua BLE
// ► Số đo mới nhất nhận từ vòng tay qua BLE, kèm thời điểm nhận.
struct WristState {
  uint32_t rxMs;
  uint16_t seq, hr, spo2, hrAge, spo2Age, lost;
  uint16_t minHr, minSpo2;        // tổng hợp 1 phút của vòng tay (gói 25 byte), 65535 = không có
  uint8_t minHrAge, minSpo2Age;   // số giây kể từ khi phút đó đóng, 255 = không có
  uint8_t flags;
  int8_t rssi;
};
static WristState wrist = {};
static uint32_t wristPackets = 0;
static uint16_t wristLostAtLastSnapshot = 0;
static uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
// ★★★ KHU N2: NHẬN BLE TỪ VÒNG TAY ★★★
// Bắt gói quảng bá của vòng tay (KHU V4), lấy HR/SpO2 để gửi lên và để ghép với ngã (KHU N6).
// ► Được BLE gọi mỗi khi thấy một gói quảng bá. Lọc đúng gói của vòng tay, giải mã 25 byte
//   (bố cục wrist_ble.h) vào WristState. Chạy trong ngữ cảnh BLE nên chép dữ liệu có khóa.
static void scanCallback(ble_gap_evt_adv_report_t *report) {
  uint8_t m[32];
  uint8_t len = Bluefruit.Scanner.parseReportByType(report, BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA, m, sizeof(m));
  bool v2 = len >= WRIST_ADV_LEN;  // gói 25 byte có bản tổng hợp 1 phút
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
// ► Lấy bản sao an toàn của WristState để dùng trong loop().
static WristState wristSnapshot() {
  taskENTER_CRITICAL();
  WristState w = wrist;
  taskEXIT_CRITICAL();
  return w;
}

// ---------------------------------------------------------------- còi và đèn
static uint32_t buzzerUntil = 0;
static void beepFor(uint32_t ms, uint32_t now) {
  buzzerUntil = now + ms;
  if (!buzzerUntil) buzzerUntil = 1;
  nrf_gpio_pin_set(BUZZER);
}
// ► Còi và LED: có cảnh báo -> còi kêu/ngắt mỗi 0,5 s, LED nháy 2 Hz;
//   có lỗi (IMU, mất vòng tay > 5 s, ...) -> LED chớp 2 s một lần; bình thường -> chớp 5 s một lần.
static void feedback(bool active, bool fault, uint32_t now) {
  if (buzzerUntil && (int32_t)(now - buzzerUntil) >= 0) { buzzerUntil = 0; nrf_gpio_pin_clear(BUZZER); }
  // Bản demo (2026-12-11): cảnh báo đã chốt kêu liên tục (0,5 s kêu / 0,5 s nghỉ)
  // đến khi người đeo giữ nút 5 s để hủy.
  if (!buzzerUntil) ((active && (now / 500) % 2 == 0) ? nrf_gpio_pin_set(BUZZER) : nrf_gpio_pin_clear(BUZZER));
  bool led;
  if (active) led = (now / 250) % 2;          // cảnh báo: nháy 2 Hz
  else if (fault) led = (now % 2000) < 100;   // lỗi: chớp ngắn mỗi 2 s
  else led = (now % 5000) < 30;               // bình thường: chớp rất ngắn mỗi 5 s
  led ? nrf_gpio_pin_set(LED) : nrf_gpio_pin_clear(LED);
}

// ---------------------------------------------------------------- truyền LoRa (chuyển từ transport.c của node)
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
// ► Khởi tạo LoRa: 433,92 MHz, băng thông 500 kHz, SF7, CR 4/5, sync word 0x12, 7 dBm, có CRC.
//   Relay và gateway phải dùng ĐÚNG bộ thông số này mới nghe được nhau.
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
  eligibleMs = now + 3200;  // thời gian chờ sau khởi động theo giao thức
}
// ► Đặt snapshot mới nhất chờ gửi (chỉ giữ cái mới nhất, cái cũ bị thay).
static void transportSnapshot(const uint8_t f[70]) {
  memcpy(snapshotFrame, f, 70);
  snapshotPending = true;
}
// ► Xếp sự kiện vào hàng đợi 2 chỗ. Sự kiện luôn được ưu tiên gửi trước snapshot.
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
// ► Sau mỗi lần phát: tính thời gian phải nghỉ (>= 99 lần thời gian phát, giới hạn chu kỳ
//   phát 1 % của băng 433 MHz). Mỗi sự kiện được phát 3 lần để tăng khả năng tới nơi.
static void sentOrTimedOut(uint32_t now, bool success) {
  radio.finishTransmit();  // về chế độ chờ + xóa ngắt trước thời gian nghỉ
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
// ★★★ KHU N8: GỬI LoRa ★★★
// Gửi EVENT (ưu tiên, chờ xác nhận, gửi lại) và SNAPSHOT qua Ra-02. Relay nhận ở KHU R1.
// ► Bộ lập lịch LoRa (gọi mỗi vòng loop): hết giờ nghỉ thì phát sự kiện trước, rồi snapshot.
//   Snapshot cũ hơn 2 s thì bỏ. Trước khi phát cập nhật tuổi số đo, số thứ tự và CRC.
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

// ---------------------------------------------------------------- logic node (chuyển từ main.c của node)
static sw_persistent persistent;
static sw_features features;
static sw_button button;
// Bản demo: khi đang chốt cảnh báo NGÃ/SINH HIỆU, giữ nút 5 s thì hủy tại chỗ, còn nhấn
// 1-5 s rồi nhả thì nâng lên MANUAL_SOS. Lõi dùng chung nâng lên SOS ngay ở giây thứ 1 khi
// vẫn đang giữ, nên không bao giờ hủy được cảnh báo ngã bằng giữ 5 s. Lúc rảnh/SOS: giữ như lõi.
// ► Nút bấm khi đang cảnh báo ngã/sinh hiệu: giữ 5 s -> LOCAL_CLEAR (hủy);
//   bấm 1-5 s rồi thả -> chuyển thành MANUAL_SOS (người đeo xác nhận cần giúp).
static uint8_t demoFallButton(uint8_t action, uint32_t now) {
  static bool wasPressed = false, armed = false, done = false;
  const uint8_t k = persistent.kind;
  const bool pressed = button.stable;
  uint8_t out = action;
  if (k == SW_FALL_SUSPECT || k == SW_VITAL_ALERT) {
    if (action == SW_MANUAL_SOS) out = 0;  // để đến lúc nhả nút mới quyết định
    const uint32_t held = now - button.pressed_since;
    if (!pressed) {
      if (wasPressed && armed && !done && held >= 1000) out = SW_MANUAL_SOS;
      armed = true;  // chỉ tính lần nhấn bắt đầu sau khi có cảnh báo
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
// ★★★ KHU N5: SỰ KIỆN CẢNH BÁO (NGÃ / SOS / SINH HIỆU) ★★★
// Đổi trạng thái cảnh báo, lưu nhật ký vào flash, bật còi, đưa gói EVENT vào hàng đợi LoRa (KHU N8).
// ► Tạo một sự kiện mới (ngã, SOS, sinh hiệu, hủy): cấp số thứ tự, ghi trạng thái cảnh báo vào
//   nhật ký flash, kêu còi, đóng gói EVENT 20 byte và xếp hàng gửi LoRa.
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
  beepFor(persistent.kind ? 600 : 120, now);  // báo bằng còi trước khi ghi flash
  persistTransition(now);
  uint8_t encoded[20];
  sw_encode_event(encoded, &header, code, reason);
  if (!transportEvent(encoded)) eventQueueFault = true;
  Serial.printf("EVENT %s seq=%lu journal=%s\n",
                code == SW_LOCAL_CLEAR ? "LOCAL_CLEAR" : code == SW_MANUAL_SOS ? "MANUAL_SOS"
                : code == SW_VITAL_ALERT ? "VITAL_ALERT" : "FALL_SUSPECT",
                (unsigned long)header.sequence, journalDirty ? "FAILED" : "ok");
}
// ---------------------------------------------------------------- hợp nhất sinh hiệu (2026-12-11)
// Tổng hợp HR/SpO2 1 phút của vòng tay + IMU bo ngực. Ngưỡng: SpO2 < 90 % (thiếu oxy; 90-94 theo dõi),
// nặng < 85 %, HR < 50 hoặc > 120 bpm, khớp cảnh báo trên OLED vòng tay. "Nằm yên": độ lệch chuẩn
// của |a| trong cửa sổ 5 s < 0,05 g (dữ liệu bo ngực 11-12/2026: đứng/ngồi/nằm trung vị
// 0,016-0,020 g, đi bộ p5 0,061 g); phút nằm yên = >= 8 trong 12 cửa sổ gần nhất là yên.
// - sau FALL_SUSPECT (<= 180 s): SpO2 < 92 % hoặc HR bất thường -> nâng lên VITAL_ALERT;
// - nằm yên: SpO2 nặng thì báo ngay, hoặc SpO2 < 90 / HR bất thường 2 phút liền -> VITAL_ALERT;
// - đang cử động: số thấp coi như nhiễu do chuyển động (ghi log, không báo).
// Bit lý do của VITAL_ALERT: bit0 vượt ngưỡng, bit2 SpO2 thấp, bit3 HR bất thường, bit4 sau ngã.
static const float STILL_STD_G = 0.05f;
static uint16_t stillBits = 0;   // 12 cửa sổ gần nhất, bit0 là mới nhất
static uint8_t stillWindows = 0; // số cửa sổ đã ghi (tối đa 12)
static uint32_t lastMinuteEnd = 0;
static uint8_t lowMinutes = 0;
// ► Ghi nhận mỗi cửa sổ 5 s có "nằm yên" không (độ lệch chuẩn |a| < 0,05 g).
//   Giữ 12 cửa sổ gần nhất (1 phút); stillCount() đếm số cửa sổ yên.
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
// ★★★ KHU N6: GHÉP NGÃ + SINH HIỆU -> VITAL_ALERT ★★★
// Sau khi ngã, nếu SpO2 thấp hoặc nhịp tim bất thường thì nâng lên cảnh báo sinh hiệu.
// ► Hợp nhất sinh hiệu, xét 1 lần mỗi bản tổng hợp phút của vòng tay:
//   - trong 180 s sau khi ngã: SpO2 < 92 hoặc HR bất thường -> VITAL_ALERT;
//   - đang nằm yên (>= 8/12 cửa sổ): SpO2 < 85 -> báo ngay;
//     SpO2 < 90 hoặc HR < 50 / > 120 kéo dài 2 phút -> báo.
//   Chỉ xét khi nằm yên vì đo quang ở cổ tay khi cử động không đáng tin.
static void vitalService(const WristState &w, uint32_t now) {
  if (!w.rxMs || now - w.rxMs > 5000) return;
  bool hasHr = w.minHr != 65535 && w.minHrAge != 255, hasSp = w.minSpo2 != 65535 && w.minSpo2Age != 255;
  if (!hasHr && !hasSp) return;
  uint8_t age = hasHr ? w.minHrAge : w.minSpo2Age;
  if (hasHr && hasSp && w.minSpo2Age < age) age = w.minSpo2Age;
  uint32_t minuteEnd = w.rxMs - (uint32_t)age * 1000U;
  if (lastMinuteEnd && (int32_t)(minuteEnd - lastMinuteEnd) < 30000) return;  // vẫn là phút cũ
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

// ★★★ KHU N7: ĐÓNG GÓI SNAPSHOT 70 BYTE (MỖI 5 S) ★★★
// Gồm 10 đặc trưng IMU, HR/SpO2 vòng tay, cờ trạng thái. Server dùng đặc trưng này cho AI vận động (KHU S4).
// ► Mỗi 5 s: kết thúc cửa sổ đặc trưng IMU, gom số đo vòng tay (cộng thêm tuổi), cờ trạng thái,
//   đóng gói SNAPSHOT 70 byte, xếp chờ gửi và in dòng SNAP qua USB.
static void makeSnapshot(uint32_t now) {
  sw_snapshot s;
  memset(&s, 0, sizeof(s));
  s.header = (sw_header){SAFEWEAR_NODE_ID, persistent.boot_counter, 0, now};
  WristState w = wristSnapshot();
  bool seen = w.rxMs && now - w.rxMs <= 5000;
  uint32_t since = now - w.rxMs;
  uint32_t hrAge = (uint32_t)w.hrAge + since, spo2Age = (uint32_t)w.spo2Age + since;
  // Vòng tay gửi đúng số đang hiện trên OLED (tức thời, đang giữ hoặc tổng hợp 1 phút) kèm tuổi thật;
  // chuyển tiếp giống SpO2 để web khớp với vòng tay.
  bool hrOk = seen && (w.flags & WRIST_HR_VALID) && w.hrAge != 65535 && hrAge <= 65000;
  // Vòng tay giữ SpO2 đạt gần nhất tối đa 60 s kèm tuổi thật;
  // chuyển tiếp khi tuổi còn vừa trường u16 (60 s + 5 s dư cho BLE).
  bool spo2Ok = seen && (w.flags & WRIST_SPO2_VALID) && w.spo2Age != 65535 && spo2Age <= 65000;
  s.hr = hrOk ? w.hr : SW_UNKNOWN;
  s.spo2 = spo2Ok ? w.spo2 : SW_UNKNOWN;
  s.hr_age = hrOk ? (uint16_t)hrAge : SW_UNKNOWN;
  s.spo2_age = spo2Ok ? (uint16_t)spo2Age : SW_UNKNOWN;
  s.battery_mv = SW_UNKNOWN;  // chưa đo: chưa có mạch chia áp đã kiểm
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

// Luồng IMU thô để thu dữ liệu ngoại tuyến (docs/ml-data.md): mặc định tắt;
// máy tính gửi 'r' để bật, 's' để tắt. Mỗi dòng: "I <ms> <ax> <ay> <az> <gx> <gy> <gz>"
// là số đếm thô của MPU6050 với 4096 LSB/g và 32,8 LSB/dps. Không bao giờ chặn vòng lặp:
// dòng nào không vừa FIFO USB thì bỏ và đếm lại.
static bool rawStream = false;
static uint32_t rawDropped = 0;
static void mlPrintHistory();
// ► Lệnh qua USB khi thử nghiệm: 'r' / 's' bật/tắt in dữ liệu IMU thô, 'h' in lịch sử ML.
static void serviceSerialCommands() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'r') { rawStream = true; rawDropped = 0; Serial.println("RAW on 4096"); }
    else if (c == 's') { rawStream = false; Serial.printf("RAW off dropped=%lu\n", (unsigned long)rawDropped); }
    else if (c == 'h') mlPrintHistory();
  }
  if (rawStream && !Serial) rawStream = false;  // máy tính đã đóng cổng
}
static void streamRaw(float x, float y, float z, uint32_t now) {
  if (!rawStream) return;
  char line[72];
  int n = snprintf(line, sizeof(line), "I %lu %d %d %d %d %d %d\n", (unsigned long)now, (int)lroundf(x * 4096.0f),
                   (int)lroundf(y * 4096.0f), (int)lroundf(z * 4096.0f), gyroRaw[0], gyroRaw[1], gyroRaw[2]);
  if (n > 0 && Serial.availableForWrite() >= n) Serial.write((const uint8_t *)line, n);
  else rawDropped++;
}

// ---------------------------------------------------------------- phát hiện ngã bằng ML trên bo
// Mỗi 1 s, lấy 5 s mẫu IMU gần nhất, tính cùng đặc trưng schema-1 như gói LoRa,
// rồi tính đặc trưng theo phương thẳng đứng và chạy rừng ngẫu nhiên trong fall_model.h
// (tools/export_fall_model_c.py). 2 cửa sổ liên tiếp có >= 10/15 cây bỏ phiếu ngã và
// nghiêng >= 70 độ -> sự kiện FALL_SUSPECT (mlFallService).
#include "fall_model.h"
// ► ML phát hiện ngã. ML_UP là hướng "thẳng đứng" của bo khi đeo đứng (hiệu chuẩn),
//   dùng để tính góc nghiêng của người.
static const double ML_UP[3] = {-0.0927778, -0.0458843, 0.9647808};  // hiệu chuẩn bo ngực mới 2026-12-11
// 10/15 x2 (trước là 11/15 x3, đã bỏ lỡ cú ngã thật đầu tiên ngày 2026-12-11): vẫn bắt 18/18 cú ngã
// khi phát lại kiểu bỏ-một-phiên, báo nhầm 2,9/giờ so với 1,7/giờ, độ trễ trung vị 2,3 s so với 3,3 s.
static const uint8_t ML_NEED_VOTES = 10, ML_CONSECUTIVE = 2;
// Cổng tư thế (2026-12-11, sau khi 10/15 x2 báo nhầm hai lần lúc chạy với 14/15 phiếu): cửa sổ chỉ
// được tính nếu thân người nghiêng >= 70 độ so với tư thế đứng (lớn nhất của các trung bình 0,5 s
// trong cửa sổ 5 s). Trong mọi phiên đã ghi: chạy tối đa 57 độ, nhảy p95 63, đi/vấp/ngồi mạnh <= 72;
// cửa sổ ngã p5 là 88 độ.
static const float ML_MIN_TILT_DEG = 70.0f;
static float mlLastTilt = 0;
// Nhật ký trong RAM các đợt có cửa sổ >= 6 phiếu (mất khi tắt nguồn); gửi 'h' qua USB để in ra.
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

// ► Đẩy mẫu gia tốc vào vòng đệm 300 mẫu (6 s ở 50 Hz).
static void mlPush(float x, float y, float z, uint32_t now) {
  mlRing[mlHead] = {now, x, y, z};
  mlHead = (mlHead + 1) % 300;
  if (mlCount < 300) mlCount++;
}

// Trả về số phiếu của các cây cho 5 s kết thúc ở mẫu mới nhất, hoặc -1 nếu cửa sổ không hợp lệ
// (một lần đọc IMU hỏng để lại khoảng trống >60 ms, sw_features_finish sẽ từ chối).
// ★★★ KHU N4: AI PHÁT HIỆN NGÃ: TÍNH ĐẶC TRƯNG + HỎI 15 CÂY ★★★
// Lấy 5 s IMU gần nhất -> 10 đặc trưng (KHU N3) -> đổi sang phương đứng/ngang + góc nghiêng
// (dùng ML_UP) -> 9 đặc trưng -> 15 cây Random Forest trong include/fall_model.h bỏ phiếu.
// Trả về số cây nói "ngã" (0..15).
// ► Tính 9 đặc trưng trên 5 s gần nhất: gia tốc dọc, ngang, góc nghiêng lớn nhất, độ lệch chuẩn,
//   min, max, RMS, độ giật, độ lệch chuẩn 1 s cuối. Cho 15 cây quyết định bỏ phiếu
//   (sw_fall_model_votes) và trả số phiếu "ngã".
static int mlEvaluate() {
  if (mlCount < 250) return -1;
  uint32_t last = mlRing[(mlHead + 299) % 300].t, start = last - 4980;
  sw_features wf;
  sw_features_begin(&wf, start);
  double un0 = sqrt(ML_UP[0] * ML_UP[0] + ML_UP[1] * ML_UP[1] + ML_UP[2] * ML_UP[2]);
  double cx = 0, cy = 0, cz = 0;
  uint8_t cn = 0;
  mlLastTilt = 0;
  for (uint16_t k = mlCount; k > 0; --k) {  // cũ nhất trước
    const MlSample &s = mlRing[(mlHead + 300 - k) % 300];
    if ((int32_t)(s.t - start) < 0) continue;
    sw_features_add(&wf, s.x, s.y, s.z, s.t);
    cx += s.x; cy += s.y; cz += s.z;
    if (++cn == 25) {  // trung bình 0,5 s -> góc nghiêng so với tư thế đứng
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

// Bản demo/sản phẩm (env chest-demo): mô hình trên bo thay luật ngưỡng làm nguồn kích hoạt
// FALL_SUSPECT; SOS, VITAL_ALERT, nhật ký, còi và sự kiện LoRa chạy như bản thật.
// ★★★ KHU N4b: AI PHÁT HIỆN NGÃ: QUYẾT ĐỊNH CẢNH BÁO ★★★
// Mỗi 1 s: >= 10/15 phiếu VÀ nghiêng >= 70 độ, đúng 2 lần liên tiếp -> sự kiện FALL_SUSPECT (KHU N5).
// ► Mỗi 1 s: >= 10/15 phiếu "ngã" VÀ nghiêng >= 70 độ trong 2 lần liên tiếp -> FALL_SUSPECT.
//   Yêu cầu 2 lần liên tiếp để giảm báo nhầm khi cúi người hay ngồi xuống mạnh.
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

// ► Khởi động: cấp nguồn cảm biến, cấu hình chân, đọc nhật ký flash và tăng số lần khởi động,
//   bật BLE quét vòng tay, cấu hình IMU và LoRa.
void setup() {
  nrf_gpio_cfg_output(VCC_CTRL);
  nrf_gpio_pin_set(VCC_CTRL);  // bật nguồn 3,3 V cho Ra-02/MPU/còi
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
  delay(100);  // chờ nguồn ổn định
  uint32_t now = millis();
  persistTransition(now);  // định danh khởi động phải được lưu bền trước khi gửi khung nào
  if (persistent.kind) beepFor(600, now);  // khôi phục cảnh báo đang hoạt động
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

// ★★★ KHU N9: VÒNG LẶP CHÍNH BO NGỰC ★★★
// Mỗi vòng: nút SOS, đọc IMU (N1), AI ngã (N4), sinh hiệu (N6), snapshot (N7), LoRa (N8).
// ► Lặp mãi (không chặn):
//   1. Đọc nút SOS -> tạo sự kiện nếu có.
//   2. Mỗi 5 s: makeSnapshot().
//   3. Mỗi 20 ms (50 Hz): đọc IMU, cộng vào đặc trưng và ML; đọc trễ thì ghi nhận mẫu mất.
//   4. transportService() gửi LoRa, vitalService() xét sinh hiệu, feedback() còi/LED,
//      mlFallService() phát hiện ngã.
void loop() {
  uint32_t now = millis();
  serviceSerialCommands();
  bool sosPressed = nrf_gpio_pin_read(SOS_PIN) == 0;
  static bool sosLogged = false;
  static uint32_t sosSince = 0;
  if (sosPressed != sosLogged) {  // log mức chân thô: giúp kiểm tra dây nút bấm
    Serial.printf("SOS pin %s (previous state lasted %lu ms)\n", sosPressed ? "PRESSED" : "released",
                  (unsigned long)(now - sosSince));
    sosLogged = sosPressed;
    sosSince = now;
  }
  uint8_t action = sw_button_update(&button, sosPressed, persistent.kind, now);
  action = demoFallButton(action, now);
  if (action) eventTransition(action, 0x02, now);
  if (journalDirty && now - journalRetry >= 1000) persistTransition(now);

  // Đóng cửa sổ nửa mở TRƯỚC khi thêm mẫu nằm đúng ở mép cuối của nó.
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
