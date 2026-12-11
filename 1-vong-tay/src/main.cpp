// ========================================================================
// TỔNG QUAN: chương trình chính của VÒNG TAY (ESP32-C3)
// Việc của vòng tay: đo nhịp tim (HR) và SpO2 bằng cảm biến quang MAX30102, hiện lên
// OLED, và phát số đo qua BLE cho bo ngực mỗi 1 s.
//
// Đường đi của dữ liệu trong file này:
//   MAX30102 --I2C--> ppgPoll() đọc FIFO (25 mẫu/s, mỗi mẫu có kênh đỏ + hồng ngoại IR)
//     -> ppgPush() đưa mẫu vào cửa sổ trượt (spo2_measurement.c)
//     -> ppgCalculate() lấy kết quả mỗi ~1 s, quyết định nhận hay bỏ, giữ số tốt gần nhất
//     -> minuteService() tổng hợp 60 s (trung vị, bỏ ngoại lai) cho số ổn định
//     -> oledService() vẽ màn hình, advertise() phát gói BLE 25 byte
//
// Bắt đầu đọc từ setup() và loop() ở cuối file.
// Ký hiệu: HR lưu x10 (725 = 72,5 bpm), SpO2 lưu x100 (9750 = 97,50 %),
// 65535 (UNKNOWN) = chưa có số.
// ========================================================================
#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEAdvertising.h>
#include <U8g2lib.h>  // olikraus/U8g2 2.36.18, giấy phép BSD-2-Clause
#include <math.h>
#include <esp_system.h>
#include <string.h>
#include "wrist_ble.h"

extern "C" {
#include "spo2_measurement.h"
#include "optical_exposure.h"
#include "minute_summary.h"
}

static const int SDA_PIN = 0, SCL_PIN = 1, LED_PIN = 8;  // LED xanh của SuperMini, tích cực mức thấp
static const uint8_t MAX_ADDR = 0x57;
static const uint16_t UNKNOWN = 65535;
// Thử tự chỉnh độ sáng LED ngày 27/11 không tăng được tỷ lệ có số đo.
// Giữ cấu hình thu cố định như trước để so sánh lần sau.
static const bool AUTO_EXPOSURE = false;
// Các cặp dòng LED dùng khi quét so với LK87 (dải ADC cố định 2048 nA; 0x20 = 6,4 mA, 0,2 mA/LSB).
// Cấu hình "sáng" gấp đôi dòng/4096 nA thử ngày 2026-12-10 cho ít cửa sổ đạt hơn mà không
// chính xác hơn nên đã bỏ. Gửi '0'..'5' qua USB để chọn cặp và cấu hình lại MAX30102
// (xóa cửa sổ, lịch sử và giá trị đang giữ). Mặc định là cặp 0.
static const uint8_t LED_PAIRS[][2] = {
    {0x20, 0x18},  // 0: cơ bản, DC ~180k đỏ / ~160k IR (khoảng 65 % toàn thang)
    {0x18, 0x18},  // 1: giảm đỏ
    {0x20, 0x10},  // 2: giảm IR
    {0x18, 0x12},  // 3: giảm cả hai 25 %
    {0x24, 0x1C},  // 4: tăng cả hai ~15 %, DC ước tính ~200k / ~185k (bão hòa ở 250k)
    {0x10, 0x0C},  // 5: nửa dòng
};
static const uint8_t LED_PAIR_COUNT = sizeof(LED_PAIRS) / sizeof(LED_PAIRS[0]);
static uint8_t ledPair = 0;
static void applyProfileLeds();

static bool maxOk = false, ppgGap = true;
static uint32_t maxRetry = 0, lastPpgMs = 0, maxActivityMs = 0;
static uint16_t ppgLost = 0;
static uint32_t totalSamples = 0, calculationUs = 0;
// Thuật toán RF giả định FS = 25 Hz, nhưng bộ dao động của MAX30102 này chạy nhanh ~3 %
// (đo được 25,83-25,95 mẫu/s trong log 2026-12-10), nên HR bị đọc thấp ~3 %.
// Đo tốc độ thật từ các lần đọc FIFO liên tục rồi chỉnh lại HR (không chỉnh SpO2: R không phụ thuộc tốc độ).
static uint32_t rateReadMs = 0, rateSpanMs = 0, rateSamples = 0;
static bool rateCounting = false;
// ► Tốc độ lấy mẫu thật của MAX30102, đo từ số mẫu đọc được trong >= 20 s.
//   Dùng để chỉnh lại HR vì thuật toán giả định đúng 25 Hz.
static float sampleRateHz() {
  if (rateSpanMs < 20000) return 25.0f;
  float fs = rateSamples * 1000.0f / rateSpanMs;
  return fs < 22.5f ? 22.5f : fs > 27.5f ? 27.5f : fs;
}
static uint32_t rawUntil = 0, rawDropped = 0;
static bool rawEnabled = false;
static sw_exposure exposure;
static uint32_t settleUntil = 0;
static uint16_t hr = UNKNOWN, spo2 = UNKNOWN;
static uint32_t hrMs = 0, spo2Ms = 0;
static bool hrValid = false, spo2Valid = false;
static uint32_t lastIr = 0;
// Người lao động ít khi đứng yên đủ lâu để có SpO2 mới. Phát giá trị đạt gần nhất
// kèm tuổi thật của nó trong tối đa khoảng thời gian này (u16 ms trên gói BLE);
// mất tiếp xúc hoặc lỗi cảm biến thì bỏ.
static const uint32_t SPO2_HOLD_MS = 60000;
// OLED giữ HR/SpO2 hợp lệ gần nhất không giới hạn thời gian (xem oledHrHeld); BLE giữ trong SPO2_HOLD_MS.
// Bù SpO2 cho vòng tay theo yêu cầu (2026-12-11). Giá trị vòng tay đọc thấp hơn máy kẹp ngón LK87
// ngày 2026-12-10: -2,2 (n=15), -1,4 (n=8), khoảng -5 (n=13); trung bình có trọng số -3,0.
// Chỉ hiệu chỉnh trong dải 95-99 %: độ bù chưa được kiểm chứng khi SpO2 thấp.
// Các cổng lọc và phát hiện giảm vẫn chạy trên giá trị gốc chưa bù.
// Bù SpO2 +2 (2026-12-11, trước là +3): với +3 thì 258/273 cửa sổ đạt bị kẹt ở trần 99.
// Bù HR +3 bpm (2026-12-11; trước là 0, rồi +2, +5): lần so LK87 cho ra 0 được làm
// trước khi có vỏ và với cảm biến cũ (đã thay); cần kiểm lại trên bản mới.
static const uint16_t SPO2_OFFSET_CENTI = 200, SPO2_MAX_CENTI = 9900, HR_OFFSET_X10 = 30;
static uint16_t spo2Calibrated(uint32_t centi) {
  uint32_t v = centi + SPO2_OFFSET_CENTI;
  // Trần 99 % (2026-12-11): độ bù không được đẩy số đo lên 100 %.
  return (uint16_t)(v > SPO2_MAX_CENTI ? SPO2_MAX_CENTI : v);
}
// Ngưỡng cảnh báo cho dòng trạng thái OLED: hồ sơ NGỒI/NGHỈ (2026-12-11: hiện chỉ dùng khi ngồi;
// vòng tay không có IMU nên không biết người đang vận động). Ngưỡng sàng lọc, không phải ngưỡng lâm sàng:
// HR  < 50 cảnh báo | 50-59 hơi thấp | 60-100 bình thường (dải nghỉ của AHA) | > 100 cảnh báo khi nghỉ
// SpO2 >= 95 bình thường | 90-94 theo dõi | < 90 cảnh báo (thiếu oxy máu; theo ngưỡng y khoa)
// Ngưỡng theo mức vận động cần IMU của bo ngực (hợp nhất VITAL_ALERT dùng HR > 120 khi nằm yên).
static const uint16_t ALERT_SPO2_BELOW_CENTI = 9000, ALERT_HR_BELOW_X10 = 500, ALERT_HR_ABOVE_X10 = 1000;
static uint16_t heldSpo2 = UNKNOWN;
static uint32_t heldSpo2Ms = 0;
static bool heldSpo2Valid = false;
// Chỉ để hiển thị: HR được chấp nhận gần nhất, giữ qua lúc cử động trong cùng 60 s như SpO2
// và hiện kèm tuổi. Mất tiếp xúc, bão hòa hoặc lỗi cảm biến thì bỏ.
static uint16_t heldHr = UNKNOWN;
static uint32_t heldHrMs = 0;
static bool heldHrValid = false;
// Giá trị đang hiện được giữ qua lần khởi động lại chip (mở cổng USB, watchdog, reset mềm; không phải mất điện):
// chép vào bộ nhớ RTC sau mỗi lần tính và khôi phục khi khởi động (2026-12-11: reset làm
// "mất luôn SpO2"). Một từ kiểm tra loại dữ liệu rác sau khi cấp điện.
RTC_NOINIT_ATTR static uint16_t rtcHr, rtcSpo2;
RTC_NOINIT_ATTR static uint32_t rtcCheck;
static uint32_t rtcWord(uint16_t h, uint16_t s) { return 0xA5C30000UL ^ ((uint32_t)h << 16) ^ s ^ 0x5A5AUL; }
// ► Chép HR/SpO2 đang giữ vào RAM RTC (không bị xóa khi reset mềm) để bật lại vẫn còn số.
static void rtcSave() {
  rtcHr = heldHrValid ? heldHr : 0;
  rtcSpo2 = heldSpo2Valid ? heldSpo2 : 0;
  rtcCheck = rtcWord(rtcHr, rtcSpo2);
}

static void applyProfileLeds() {
  exposure.red = LED_PAIRS[ledPair][0];
  exposure.ir = LED_PAIRS[ledPair][1];
}
// ► Ghi / đọc thanh ghi của MAX30102 qua I2C (địa chỉ 0x57). Trả false nếu cảm biến không trả lời.
static bool writeReg(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(MAX_ADDR);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}
static bool readRegs(uint8_t reg, uint8_t *d, size_t n) {
  Wire.beginTransmission(MAX_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MAX_ADDR, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) d[i] = Wire.read();
  return true;
}
static void ppgInvalidate() { hrValid = spo2Valid = false; hr = spo2 = UNKNOWN; }
// ► Bắt đầu lại phép đo: bỏ kết quả tức thời và cửa sổ mẫu, nhưng GIỮ số tốt gần nhất.
static void ppgReset(uint32_t reason = SW_BENCH_SPO2_WARMUP) {
  lastPpgMs = 0;
  ppgGap = true;
  ppgInvalidate();
  // Giá trị đang giữ không mất khi khởi động lại phép đo (chỉnh LED, tràn FIFO, gián đoạn bus): giá trị
  // tốt gần nhất được giữ đến khi có giá trị tốt mới hơn (2026-12-11). Chỉ mất tiếp xúc da,
  // bão hòa hoặc bằng chứng giảm thật mới xóa nó (ppgCalculate).
  sw_bench_spo2_invalidate(reason);
}
static void ppgLoss(uint16_t n, uint32_t reason) {
  uint32_t t = (uint32_t)ppgLost + n;
  ppgLost = t > 65535 ? 65535 : t;
  ppgReset(reason);
}
static bool fifoReset() { return writeReg(0x04, 0) && writeReg(0x05, 0) && writeReg(0x06, 0); }
// ► Cấu hình MAX30102: kiểm mã chip (0x15), xóa FIFO, lấy trung bình 16 mẫu ở 400 Hz
//   -> 25 mẫu/s, đặt dòng LED đỏ/IR, bật chế độ SpO2 (đo cả hai kênh).
static bool maxConfigure() {
  uint8_t id = 0;
  if (!readRegs(0xFF, &id, 1) || id != 0x15) return false;
  bool ok = writeReg(0x09, 0x80) && writeReg(0x02, 0) && writeReg(0x03, 0) && fifoReset() &&
            writeReg(0x08, 0x80) &&                       // SMP_AVE 100 = trung bình 16 mẫu, không quay vòng
            writeReg(0x0A, 0x0F) &&                       // 2048 nA, SR 400 Hz, 411 us 18 bit -> 25 cặp/s
            writeReg(0x0C, exposure.red) && writeReg(0x0D, exposure.ir) &&
            writeReg(0x09, 0x03);                          // chế độ SpO2
  uint8_t discard[2];
  if (ok) ok = readRegs(0x00, discard, 2);
  ppgReset();
  maxActivityMs = millis();
  settleUntil = maxActivityMs + 500;
  return ok;
}
// ► Xử lý một mẫu (đỏ, IR) vừa đọc: bỏ qua trong 500 ms đầu khi LED đang ổn định,
//   in ra USB nếu đang bật chế độ thô 'R', đếm để đo tốc độ lấy mẫu thật,
//   rồi đưa vào cửa sổ đo (sw_bench_spo2_push).
static void ppgPush(uint32_t r, uint32_t ir) {
  if ((int32_t)(lastPpgMs - settleUntil) < 0) return;
  if (rawEnabled && (int32_t)(lastPpgMs - rawUntil) < 0) {
    char line[72];
    int n = snprintf(line, sizeof(line), "RAW %lu %lu %lu %lu\n",
                     (unsigned long)totalSamples, (unsigned long)lastPpgMs,
                     (unsigned long)r, (unsigned long)ir);
    // In chẩn đoán không được làm nghẽn việc đọc FIFO khi máy tính ngừng đọc USB.
    if (Serial.availableForWrite() >= n) Serial.write((uint8_t *)line, n);
    else ++rawDropped;
  } else rawEnabled = false;
  sw_exposure_observe(&exposure, r, ir);
  if (lastPpgMs != rateReadMs) {  // mẫu đầu tiên của một lần đọc FIFO mới
    rateCounting = rateReadMs && lastPpgMs - rateReadMs < 500;
    if (rateCounting) rateSpanMs += lastPpgMs - rateReadMs;
    rateReadMs = lastPpgMs;
  }
  if (rateCounting) ++rateSamples;
  sw_bench_spo2_push(r, ir, lastPpgMs);
  ++totalSamples;
  lastIr = ir;
}
// ► Tự chỉnh độ sáng LED. Đang TẮT (AUTO_EXPOSURE = false), giữ lại để thử sau.
static bool tuneExposure(uint32_t now) {
  if (!AUTO_EXPOSURE) return true;
  const sw_bench_spo2_result *s = sw_bench_spo2_get();
  uint8_t red, ir, actual[2];
  if (s->median_count > 0) sw_exposure_note_good(&exposure, s->last_calculation_ms);
  if (!sw_exposure_relieve(&exposure, now, &red, &ir)) {
    if (s->window_samples < SW_BENCH_SPO2_SAMPLES || !s->calculations ||
        s->reason == SW_BENCH_SPO2_QUALITY) return true;
    if (!sw_exposure_propose(&exposure, now, s->valid || s->median_count > 0,
                            s->red_dc, s->ir_dc, s->red_ac_x100, s->ir_ac_x100,
                            &red, &ir)) return true;
  }
  // Ghi nhận trước khi ghi I2C: bước khôi phục phải áp lại đúng dòng LED mong muốn.
  sw_exposure_commit(&exposure, now, red, ir);
  ppgReset();  // vẫn giữ giá trị đang giữ (xem ppgReset)
  bool ok = writeReg(0x09, 0x83) && writeReg(0x0C, red) &&
            writeReg(0x0D, ir) && fifoReset() && writeReg(0x09, 0x03) &&
            readRegs(0x0C, actual, 2) && actual[0] == red && actual[1] == ir;
  settleUntil = millis() + 500;
  Serial.printf("EXPOSURE red=%u ir=%u changes=%lu verified=%u\n", red, ir,
                (unsigned long)exposure.changes, ok ? 1 : 0);
  return ok;
}
// ★★★ KHU V1: ĐỌC CẢM BIẾN MAX30102 ★★★
// Đọc mẫu đỏ/hồng ngoại từ FIFO cảm biến (khoảng 25 mẫu/s), phát hiện mất mẫu.
// Tiếp theo: KHU V2 (tính HR/SpO2).
// ► Đọc cảm biến (gọi mỗi 20 ms):
//   1. Đọc con trỏ ghi/đọc của FIFO để biết có bao nhiêu mẫu mới; tràn FIFO thì ghi nhận mất mẫu.
//   2. Quá 200 ms không có mẫu mới -> coi là lỗi cảm biến.
//   3. Mỗi mẫu 6 byte: 3 byte đỏ + 3 byte IR (18 bit) -> ppgPush().
//   4. Lỗi I2C -> maxOk = false, thử cấu hình lại sau 1 s.
static void ppgPoll(uint32_t now) {
  uint8_t ptr[3];
  uint8_t count;
  if (!maxOk) {
    if (now - maxRetry < 1000) return;
    maxRetry = now;
    maxOk = maxConfigure();
    Serial.printf("MAX30102 %s\n", maxOk ? "online" : "not found");
    return;
  }
  if (!readRegs(0x04, ptr, 3)) goto fault;
  if (ptr[1] & 0x1F) {
    ppgLoss(ptr[1] & 0x1F, SW_BENCH_SPO2_OVERFLOW);
    if (!fifoReset()) goto fault;
    return;
  }
  count = (ptr[0] - ptr[2]) & 0x1F;
  if (!count) {
    if (now - maxActivityMs > 200) goto fault;
    return;
  }
  if (lastPpgMs && now - lastPpgMs > 200) ppgLoss(1, SW_BENCH_SPO2_STALE);
  lastPpgMs = maxActivityMs = now;
  while (count) {
    uint8_t n = count > 5 ? 5 : count, d[30];
    if (!readRegs(0x07, d, n * 6)) goto fault;
    for (uint8_t i = 0; i < n; i++) {
      uint8_t *p = d + i * 6;
      ppgPush(((uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2]) & 0x3FFFF,
              ((uint32_t)p[3] << 16 | (uint32_t)p[4] << 8 | p[5]) & 0x3FFFF);
    }
    count -= n;
  }
  return;
fault:
  maxOk = false;
  maxRetry = now;
  ppgLoss(1, SW_BENCH_SPO2_BUS);
  Serial.println("MAX30102 bus fault");
}
// HR khi tay cử động: bộ bám phổ vẫn ra một nhịp từ cửa sổ bị chuyển động lấn át, và nhịp đó
// thấp hơn thực tế (log 2026-12-10: cửa sổ chuyển động có HR trung vị 69-72 so với 78-81 khi nghỉ,
// AC của IR gấp 6-10 lần lúc nghỉ). Không có IMU thì vòng tay không đo được HR khi tay đang cử động,
// nên các cửa sổ đó không công bố HR mới. restIrAcX100 bám AC của IR ở các cửa sổ đạt (lúc yên);
// cửa sổ có AC của IR lớn hơn 3 lần mức đó bị coi là chuyển động, kể cả khi bộ phát hiện tăng vọt
// của thư viện đã thích nghi. Học bất đối xứng (2026-12-11): giảm nhanh, tăng chậm, nên biên độ lớn
// lúc đang đeo vòng (log c3-ntfy-20261210T200431Z: AC IR 2240 lúc đeo, ~60 khi ngồi) không thể
// thành mức nghỉ; trước đây cửa sổ đạt đầu tiên đặt mức này bất kể lớn nhỏ.
static float restIrAcX100 = 0;
// ► Học biên độ dao động (AC) của kênh IR lúc tay yên. Cửa sổ có AC lớn gấp 3 lần mức này
//   (irAcAbnormal) là do cử động chứ không phải mạch đập.
static void restIrAcLearn(uint32_t ac) {
  if (!ac) return;
  if (restIrAcX100 <= 0) restIrAcX100 = ac;
  else if (ac < restIrAcX100) restIrAcX100 = 0.5f * restIrAcX100 + 0.5f * ac;
  else restIrAcX100 = 0.95f * restIrAcX100 + 0.05f * ac;
}
static bool irAcAbnormal(const sw_bench_spo2_result *s) {
  return restIrAcX100 > 0 && s->ir_ac_x100 > 3.0f * restIrAcX100;
}
// Chờ sau chuyển động (2026-12-11): một cửa sổ HR dài ~8 s, nên trong 8 s sau cửa sổ chuyển động
// nó vẫn còn đuôi chuyển động. Log lúc 03:49 cho HR tức thời 63-66 ngay sau khi cử động (AC IR
// 150-270, rồi 53 < 3 lần mức nghỉ) trong khi HR thật là 77-80.
static const uint32_t HR_MOTION_HOLDOFF_MS = 8000;
static uint32_t lastMotionMs = 0;
// ► Cửa sổ có dùng được cho HR không: không có chuyển động, và đã qua 8 s kể từ lần cử động gần nhất.
static bool hrWindowUsable(const sw_bench_spo2_result *s, uint32_t now) {
  if (s->reason == SW_BENCH_SPO2_MOTION || irAcAbnormal(s)) {
    lastMotionMs = now ? now : 1;
    return false;
  }
  return !lastMotionMs || now - lastMotionMs >= HR_MOTION_HOLDOFF_MS;
}
// SpO2 thay đổi trong vài chục giây, không phải từ cửa sổ 1 s này sang cửa sổ kế tiếp (2026-12-11). Nên:
// - SpO2 mới chỉ được chấp nhận sau SPO2_SETTLE_MS đeo liên tục và với AC của IR bình thường
// (cửa sổ lúc mới đeo cho 92-93 trong khi cửa sổ đã ổn định cho 95,6-97 trong cùng log);
// - giá trị đang giữ chỉ bị bỏ khi có SPO2_DROP_CONFIRM lần tính cho bằng chứng giảm, với AC IR
// bình thường, trong SPO2_DROP_WINDOW_MS (một lần `confirm_change` lúc tay cử động ở 115,9 s đã xóa mất số).
// Đánh đổi: giảm thật khi tay đang cử động sẽ hiện muộn hơn, khi tay đã yên.
static const uint32_t SPO2_SETTLE_MS = 30000, SPO2_DROP_WINDOW_MS = 15000;
static const uint8_t SPO2_DROP_CONFIRM = 3;
static uint32_t wornSinceMs = 0, spo2DropFirstMs = 0;
static uint8_t spo2DropN = 0;
// ► Cửa sổ có dùng được cho SpO2 không: đã đeo liên tục >= 30 s và AC của IR bình thường.
static bool spo2WindowUsable(const sw_bench_spo2_result *s, uint32_t now) {
  if (!wornSinceMs || now - wornSinceMs < SPO2_SETTLE_MS) return false;
  return !irAcAbnormal(s);
}
// Tổng hợp tại thiết bị trên cửa sổ TRƯỢT 60 s, tính lại mỗi 10 s (2026-12-11: khối 1 phút cố định
// làm số như 82/99 nằm trên màn hình nhiều phút). Cửa sổ gồm 6 ô 10 s; mỗi ô giữ các giá trị
// HR / SpO2 được chấp nhận và số lần tính / số lần `aperiodic`. Ô có >= 45 % lần tính không tuần hoàn
// (không tính lúc khởi động) là "bị nhiễu" và bị bỏ; phần còn lại được rút gọn bền vững
// (trung vị, loại ngoại lai theo MAD, trung bình phần còn lại). HR cần >= 10 giá trị được chấp nhận
// trong cửa sổ, SpO2 >= 1 (mỗi giá trị đã qua cổng tương quan, tỷ số và cổng giảm).
// Không đủ giá trị -> giữ số tổng hợp tốt trước đó. Ngưỡng 45 %: lần ngồi đo 2026-12-11, phút xấu
// 46-75 %, phút sạch 16-44 % (biên mỏng, đo theo phút chứ không theo ô 10 s: cần kiểm lại).
// BLE vẫn gửi theo nhịp 60 s (bo ngực coi mỗi bản tổng hợp là một phút).
static const uint32_t SUMMARY_STEP_MS = 10000, BLE_MINUTE_MS = 60000;
static const uint8_t SUMMARY_SLOTS = 6, SLOT_CAP = 16;
static const uint8_t MINUTE_HR_MIN = 10, MINUTE_SPO2_MIN = 1, MINUTE_DISTURBED_PCT = 45;
struct SummarySlot { uint16_t hr[SLOT_CAP], sp[SLOT_CAP]; uint8_t hrN, spN, calcs, aper; bool disturbed; };
static SummarySlot slots[SUMMARY_SLOTS];
static uint8_t slotCur = 0, minuteHrUsed = 0, minuteSpo2Used = 0;
static uint32_t minuteStartMs = 0, minuteHrMs = 0, minuteSpo2Ms = 0;
static uint16_t minuteHr = SW_MINUTE_UNKNOWN, minuteSpo2 = SW_MINUTE_UNKNOWN;
static bool minuteHrValid = false, minuteSpo2Valid = false, minuteRedraw = false;
static bool minuteDisturbed = false;  // ô 10 s gần nhất bị nhiễu (dòng trạng thái)
static uint16_t bleMinHr = SW_MINUTE_UNKNOWN, bleMinSpo2 = SW_MINUTE_UNKNOWN;
static uint32_t bleMinHrMs = 0, bleMinSpo2Ms = 0, bleMinuteMs = 0;
static bool bleMinHrValid = false, bleMinSpo2Valid = false;
// ► Các hàm nhỏ quản lý 6 ô x 10 s của bản tổng hợp 60 s: xóa, thêm HR, thêm SpO2, đếm số lần tính.
static void summaryClear() { memset(slots, 0, sizeof slots); minuteDisturbed = false; }
static void summaryPushHr(uint16_t v) { SummarySlot &c = slots[slotCur]; if (c.hrN < SLOT_CAP) c.hr[c.hrN++] = v; }
static void summaryPushSpo2(uint16_t v) { SummarySlot &c = slots[slotCur]; if (c.spN < SLOT_CAP) c.sp[c.spN++] = v; }
static void summaryCount(bool aperiodic) {
  SummarySlot &c = slots[slotCur];
  if (c.calcs < 255) c.calcs++;
  if (aperiodic && c.aper < 255) c.aper++;
}
// ★★★ KHU V3: TỔNG HỢP 1 PHÚT ★★★
// Gom các giá trị hợp lệ trong 1 phút, lấy trung vị để số hiển thị ổn định.
// ► Tổng hợp 60 s, tính lại mỗi 10 s:
//   1. Chuyển sang ô 10 s mới; ô có >= 45 % lần tính "không tuần hoàn" là ô nhiễu, bị bỏ.
//   2. Gom giá trị các ô còn lại -> sw_minute_robust(): trung vị, loại ngoại lai theo MAD.
//   3. Đủ dữ liệu (HR >= 10 giá trị, SpO2 >= 1) thì cập nhật số tổng hợp; thiếu thì giữ số cũ.
//   4. Mỗi 60 s đánh dấu một "phút" mới cho gói BLE (bo ngực dùng để xét sinh hiệu).
static void minuteService(uint32_t now) {
  if (!minuteStartMs) minuteStartMs = now ? now : 1;
  if (now - minuteStartMs < SUMMARY_STEP_MS) return;
  SummarySlot &c = slots[slotCur];
  c.disturbed = c.calcs && (uint16_t)c.aper * 100U >= (uint16_t)MINUTE_DISTURBED_PCT * c.calcs;
  minuteDisturbed = c.disturbed;
  uint16_t hrBuf[SW_MINUTE_CAP], spBuf[SW_MINUTE_CAP];
  uint8_t hrN = 0, spN = 0, calcs = 0, aper = 0, bad = 0;
  for (uint8_t i = 0; i < SUMMARY_SLOTS; i++) {
    const SummarySlot &k = slots[i];
    calcs += k.calcs > 255 - calcs ? 255 - calcs : k.calcs;
    aper += k.aper > 255 - aper ? 255 - aper : k.aper;
    if (k.disturbed) { bad++; continue; }
    for (uint8_t j = 0; j < k.hrN && hrN < SW_MINUTE_CAP; j++) hrBuf[hrN++] = k.hr[j];
    for (uint8_t j = 0; j < k.spN && spN < SW_MINUTE_CAP; j++) spBuf[spN++] = k.sp[j];
  }
  uint16_t r;
  if (hrN >= MINUTE_HR_MIN && (r = sw_minute_robust(hrBuf, hrN, 50, &minuteHrUsed)) != SW_MINUTE_UNKNOWN) {
    minuteHr = r; minuteHrMs = now; minuteHrValid = true;
  } else minuteHrUsed = 0;
  if (spN >= MINUTE_SPO2_MIN && (r = sw_minute_robust(spBuf, spN, 100, &minuteSpo2Used)) != SW_MINUTE_UNKNOWN) {
    minuteSpo2 = r; minuteSpo2Ms = now; minuteSpo2Valid = true;
  } else minuteSpo2Used = 0;
  Serial.printf("MIN hr=%s%u.%u used=%u/%u spo2=%s%u.%02u used=%u/%u aperiodic=%u/%u bad_slots=%u/6%s\n",
                minuteHrUsed ? "" : "~", minuteHrUsed ? minuteHr / 10 : 0, minuteHrUsed ? minuteHr % 10 : 0,
                minuteHrUsed, hrN, minuteSpo2Used ? "" : "~",
                minuteSpo2Used ? minuteSpo2 / 100 : 0, minuteSpo2Used ? minuteSpo2 % 100 : 0,
                minuteSpo2Used, spN, aper, calcs, bad, minuteDisturbed ? " DISTURBED" : "");
  if (!bleMinuteMs || now - bleMinuteMs >= BLE_MINUTE_MS) {  // mỗi phút một bản tổng hợp cho bo ngực
    bleMinuteMs = now ? now : 1;
    // chỉ công bố cửa sổ gần nhất nếu nó được tính trong phút này (ngược lại: không có, tuổi 255)
    bleMinHrValid = minuteHrValid && now - minuteHrMs < BLE_MINUTE_MS;
    bleMinHr = minuteHr; bleMinHrMs = minuteHrMs;
    bleMinSpo2Valid = minuteSpo2Valid && now - minuteSpo2Ms < BLE_MINUTE_MS;
    bleMinSpo2 = minuteSpo2; bleMinSpo2Ms = minuteSpo2Ms;
  }
  slotCur = (uint8_t)((slotCur + 1) % SUMMARY_SLOTS);
  memset(&slots[slotCur], 0, sizeof slots[slotCur]);
  minuteStartMs = now;
  minuteRedraw = true;  // hiện bản tổng hợp mới ở lần vẽ OLED kế tiếp
}
// ★★★ KHU V2: TÍNH NHỊP TIM VÀ SpO2 ★★★
// Mỗi cửa sổ 8 s: lọc, kiểm tra chất lượng, tính HR và SpO2, loại cửa sổ tay đang cử động.
// Thuật toán chi tiết ở src/spo2_measurement.c và src/algorithm_by_RF.c.
// ► Nhận kết quả đo (khoảng 1 lần/s) và quyết định hiển thị gì:
//   1. sw_bench_spo2_poll() tính HR/SpO2 trên cửa sổ 8 s gần nhất.
//   2. Không chạm da hoặc tín hiệu bão hòa -> xóa số đang giữ.
//   3. HR hợp lệ và hrWindowUsable -> chỉnh theo tốc độ mẫu thật, cộng bù +3 bpm, lưu làm số giữ.
//   4. SpO2 hợp lệ và spo2WindowUsable -> cộng bù +2 % (trần 99 %), lưu làm số giữ.
//   5. Có 3 lần "bằng chứng SpO2 giảm" trong 15 s -> bỏ số SpO2 đang giữ (có thể giảm thật).
//   6. rtcSave() để số không mất khi reset.
static void ppgCalculate(uint32_t now) {
  if (!maxOk || !lastPpgMs || now - lastPpgMs > 160) {
    ppgInvalidate();
    return;
  }
  uint32_t before = sw_bench_spo2_get()->calculations;
  uint32_t start = micros();
  sw_bench_spo2_poll(now);
  const sw_bench_spo2_result *s = sw_bench_spo2_get();
  if (s->calculations != before) {
    calculationUs = micros() - start;
    if (s->reason != SW_BENCH_SPO2_WARMUP) summaryCount(s->reason == SW_BENCH_SPO2_APERIODIC);
    if (s->reason == SW_BENCH_SPO2_VALID) restIrAcLearn(s->ir_ac_x100);
    if (s->reason == SW_BENCH_SPO2_CONTACT || s->reason == SW_BENCH_SPO2_CLIPPED ||
        s->reason == SW_BENCH_SPO2_WEAK) wornSinceMs = 0;  // không chạm da: chờ ổn định lại
    else if (!wornSinceMs) wornSinceMs = now ? now : 1;
  }
  if (!tuneExposure(millis())) {
    maxOk = false;
    maxRetry = millis();
    ppgLoss(1, SW_BENCH_SPO2_BUS);
    return;
  }
  ppgInvalidate();
  bool hrUsable = hrWindowUsable(s, now);  // xét ở mọi lần chạy để luôn ghi nhận chuyển động
  if (s->hr_valid && s->hr_bpm <= 6553 && now - s->hr_result_ms <= 2000 && hrUsable) {
    // Bù HR: xem HR_OFFSET_X10 (+3 theo lựa chọn; lần ngồi đo với cảm biến cũ có các phút sạch
    // lệch -0,7..+1,1 bpm so với LK87 khi bù 0).
    hr = (uint16_t)(s->hr_bpm * 10 * sampleRateHz() / 25.0f + 0.5f) + HR_OFFSET_X10;
    hrMs = s->hr_result_ms;
    hrValid = true;
    heldHr = hr;
    heldHrMs = hrMs;
    heldHrValid = true;
    if (s->calculations != before) summaryPushHr(hr);
  }
  if (s->valid && s->centi_percent <= 10000 && now - s->result_ms <= 2000 && spo2WindowUsable(s, now)) {
    if (s->calculations != before) spo2DropN = 0;  // một giá trị mới được chấp nhận thì hủy các bằng chứng giảm đang chờ
    spo2 = spo2Calibrated(s->centi_percent);
    spo2Ms = s->result_ms;
    spo2Valid = true;
    heldSpo2 = spo2;
    heldSpo2Ms = spo2Ms;
    heldSpo2Valid = true;
    if (s->calculations != before) summaryPushSpo2(spo2);
  }
  if (s->reason == SW_BENCH_SPO2_CONTACT || s->reason == SW_BENCH_SPO2_CLIPPED) {
    heldSpo2Valid = heldHrValid = false;
    minuteHrValid = minuteSpo2Valid = false;  // không chạm da: không hiện tiếp bản tổng hợp
    bleMinHrValid = bleMinSpo2Valid = false;
    summaryClear();  // giá trị trước lúc đeo lại không được trộn vào cửa sổ kế tiếp
    restIrAcX100 = 0;  // đeo lại cảm biến: học lại biên độ mạch lúc nghỉ
    spo2DropN = 0;
  }
  // Không bao giờ hiện mãi một giá trị bình thường cũ khi có bằng chứng giảm thật:
  // các ứng viên bị giữ lại vì thấp hơn giá trị đang giữ (cổng bước nhảy) hoặc có R >= 1 sẽ xóa giá trị
  // đang giữ, khi có SPO2_DROP_CONFIRM ứng viên như vậy với AC IR bình thường trong SPO2_DROP_WINDOW_MS.
  // Bị giữ lại chỉ vì chuyển động thì vẫn giữ số, vì đó chính là mục đích của việc giữ.
  // Bản tổng hợp 1 phút giờ được giữ đến khi bị thay, nên cùng bằng chứng đó cũng rút nó đi.
  bool dropEvidence = s->calculations != before && !irAcAbnormal(s) &&
      (s->reason == SW_BENCH_SPO2_RATIO_HIGH ||
       // mốc thấp của thư viện (90 %) tính trên giá trị gốc; khi có bù, chỉ ứng viên
       // ở mức cảnh báo (< 90 % sau bù) mới được tính là bằng chứng giảm
       (s->reason == SW_BENCH_SPO2_LOW_UNCONFIRMED &&
        spo2Calibrated(s->raw_centi) < ALERT_SPO2_BELOW_CENTI) ||
       (s->reason == SW_BENCH_SPO2_JUMP &&
        ((heldSpo2Valid && spo2Calibrated(s->raw_centi) < heldSpo2) ||
         (minuteSpo2Valid && spo2Calibrated(s->raw_centi) < minuteSpo2))));
  if (dropEvidence) {
    if (!spo2DropN || now - spo2DropFirstMs > SPO2_DROP_WINDOW_MS) { spo2DropN = 0; spo2DropFirstMs = now; }
    if (++spo2DropN >= SPO2_DROP_CONFIRM) {
      heldSpo2Valid = false;
      minuteSpo2Valid = false;
      bleMinSpo2Valid = false;
      spo2DropN = 0;
    }
  }
  ppgGap = s->window_samples < SW_BENCH_SPO2_SAMPLES;
  rtcSave();
}

// ► Đổi mã lý do (spo2_measurement.h) thành chữ ngắn để in log qua USB.
static const char *qualityReason(uint32_t reason) {
  switch (reason) {
    case SW_BENCH_SPO2_WARMUP: return "warmup";
    case SW_BENCH_SPO2_CONTACT: return "contact";
    case SW_BENCH_SPO2_CLIPPED: return "clipped";
    case SW_BENCH_SPO2_QUALITY: return "quality";
    case SW_BENCH_SPO2_STALE: return "stale";
    case SW_BENCH_SPO2_BUS: return "bus";
    case SW_BENCH_SPO2_OVERFLOW: return "overflow";
    case SW_BENCH_SPO2_VALID: return "accepted";
    case SW_BENCH_SPO2_APERIODIC: return "aperiodic";
    case SW_BENCH_SPO2_WEAK: return "weak";
    case SW_BENCH_SPO2_CORRELATION: return "red_ir_mismatch";
    case SW_BENCH_SPO2_JUMP: return "confirm_change";
    case SW_BENCH_SPO2_MOTION: return "motion";
    case SW_BENCH_SPO2_RATIO_HIGH: return "ratio_high";
    case SW_BENCH_SPO2_LOW_UNCONFIRMED: return "low_unconfirmed";
    default: return "algorithm";
  }
}

static BLEAdvertising *adv;
static uint16_t advSeq = 0;
static void put16(uint8_t *p, uint16_t v) {
  p[0] = v & 0xFF;
  p[1] = v >> 8;
}

static bool shownHr(uint32_t now, uint16_t *v, bool *summary);
static bool shownSpo2(uint32_t now, uint16_t *v, bool *summary);
static uint16_t ageMs(uint32_t now, uint32_t at) {
  uint32_t a = now - at;
  return a > 65534U ? 65534U : (uint16_t)a;  // 65535 nghĩa là UNKNOWN trên gói tin
}

// ★★★ KHU V4: PHÁT BLE SANG BO NGỰC ★★★
// Đóng gói 25 byte (HR, SpO2, cờ chất lượng) và phát quảng bá BLE. Bo ngực nhận ở KHU N2.
// ► Phát gói BLE 25 byte mỗi 1 s (bố cục trong wrist_ble.h): HR và SpO2 ĐANG HIỆN trên OLED
//   kèm tuổi của số đo, cờ trạng thái, số mẫu mất, mức DC của IR, bản tổng hợp 1 phút.
//   Đồng thời in dòng ADV/PPG qua USB để theo dõi.
static void advertise(uint32_t now) {
  bool fresh = maxOk && lastPpgMs && now - lastPpgMs <= 160;
  bool hv = hrValid && fresh && now - hrMs <= 2000;
  bool sv = spo2Valid && fresh && now - spo2Ms <= 2000;
  bool held = heldSpo2Valid && fresh && now - heldSpo2Ms <= SPO2_HOLD_MS;
  uint8_t m[WRIST_ADV_LEN] = {0xFF, 0xFF, 'H', WRIST_ADV_VERSION};
  put16(m + 4, ++advSeq);
  // Byte 6-13 mang đúng số lớn đang hiện trên OLED (2026-12-11: web phải khớp vòng tay),
  // kèm tuổi thật của số đó; bản tổng hợp 1 phút vẫn ở byte 19-24.
  uint16_t shHr = 0, shSp = 0;
  bool hrSum = false, spSum = false;
  bool hs = shownHr(now, &shHr, &hrSum), ss = shownSpo2(now, &shSp, &spSum);
  put16(m + 6, hs ? shHr : UNKNOWN);
  put16(m + 8, ss ? shSp : UNKNOWN);
  put16(m + 10, hs ? ageMs(now, hrSum ? minuteHrMs : heldHrMs) : UNKNOWN);
  put16(m + 12, ss ? ageMs(now, spSum ? minuteSpo2Ms : heldSpo2Ms) : UNKNOWN);
  m[14] = (hs ? WRIST_HR_VALID : 0) | (ss ? WRIST_SPO2_VALID : 0) | (!maxOk ? WRIST_PPG_FAULT : 0) |
          ((ppgGap || !fresh) ? WRIST_SENSOR_GAP : 0);
  put16(m + 15, ppgLost);
  uint32_t dc = lastIr / 16;
  put16(m + 17, dc > 65535 ? 65535 : dc);
  // Bản tổng hợp 1 phút cho bo ngực hợp nhất; bị rút khi mất tiếp xúc, giống giá trị đang giữ.
  uint32_t ha = (now - bleMinHrMs) / 1000, sa = (now - bleMinSpo2Ms) / 1000;
  bool mh = bleMinHrValid && ha < 255, ms = bleMinSpo2Valid && sa < 255;
  put16(m + 19, mh ? bleMinHr : UNKNOWN);
  put16(m + 21, ms ? bleMinSpo2 : UNKNOWN);
  m[23] = mh ? (uint8_t)ha : 255;
  m[24] = ms ? (uint8_t)sa : 255;
  BLEAdvertisementData d;
  d.setFlags(0x06);
  d.setManufacturerData(std::string((const char *)m, sizeof(m)));
  adv->stop();
  adv->setAdvertisementData(d);
  adv->start();
  // Trên Serial, spo2= chỉ là số mới (<=2 s) cho công cụ đo; hold= là số được gửi qua BLE.
  Serial.printf("ADV seq=%u hr=%s%u spo2=%s%u ir=%lu flags=0x%02X lost=%u hold=%s%u hold_age=%lu\n", advSeq, hv ? "" : "~",
                hv ? hr / 10 : 0, sv ? "" : "~", sv ? spo2 / 100 : 0, (unsigned long)lastIr, m[14], ppgLost,
                held ? "" : "~", held ? heldSpo2 / 100 : 0, held ? (unsigned long)(now - heldSpo2Ms) : 0UL);
  const sw_bench_spo2_result *s = sw_bench_spo2_get();
  Serial.printf("PPG samples=%lu window=%lu q=%s corr=%.3f acf=%.3f red_dc=%lu ir_dc=%lu red_ac=%.2f ir_ac=%.2f median=%lu s100=%u calc_us=%lu prof=%c fs=%.2f\n",
                (unsigned long)totalSamples, (unsigned long)s->window_samples, qualityReason(s->reason),
                ((int32_t)s->correlation_ppm - 1000000) / 1000000.0,
                s->periodicity_ppm / 1000000.0, (unsigned long)s->red_dc, (unsigned long)s->ir_dc,
                s->red_ac_x100 / 100.0, s->ir_ac_x100 / 100.0, (unsigned long)s->median_count,
                sv ? spo2 : UNKNOWN, (unsigned long)calculationUs, (char)('0' + ledPair), sampleRateHz());
}

// OLED 0,96" SSD1306 trên chân riêng (I2C phần mềm, vì C3 chỉ có một bộ I2C đang dùng cho
// MAX30102). Vẽ lại định kỳ, và sớm hơn (tối đa 3 s một lần) khi trạng thái đo thay đổi,
// để lời nhắc "giữ yên tay" theo kịp tín hiệu. Ngoài ra màn hình đứng yên để bus hiển thị
// không hoạt động lúc đang lấy mẫu PPG. Mỗi vòng lặp chỉ gửi một trang 8 điểm ảnh (~60 ms),
// nên FIFO của MAX30102 vẫn được đọc kịp trong giới hạn 160/200 ms.
static const int OLED_SDA = 3, OLED_SCL = 4;
static const uint32_t OLED_PERIOD_MS = 10000, OLED_STATUS_MIN_MS = 3000;  // 10 s (2026-12-11, trước là 15 s)
static U8G2_SSD1306_128X64_NONAME_F_SW_I2C oled(U8G2_R2, OLED_SCL, OLED_SDA, U8X8_PIN_NONE);
static uint8_t oledPage = 8;  // 8 = không có trang nào đang chờ
static uint32_t oledNext = 0, oledLast = 0, oledPageMaxUs = 0;
// Vẽ lại sớm khi số thay đổi lớn (2026-12-11): chu kỳ vẽ là 10 s, nhưng khi số sẽ hiện lệch với số
// đang vẽ >= 10 bpm / >= 2 % SpO2, hoặc số xuất hiện/biến mất, thì vẽ lại ngay
// (giới hạn tần suất như khi đổi trạng thái). Cách chọn số giữ nguyên.
static const uint16_t OLED_BIG_HR_X10 = 100, OLED_BIG_SPO2_CENTI = 200;
static uint16_t oledDrawnHr = 0, oledDrawnSpo2 = 0;
static bool oledDrawnHrOk = false, oledDrawnSpo2Ok = false;

// Trạng thái hiển thị, chỉ ba trạng thái (2026-12-11):
// DANG DO          đang hiện số mới hoặc đang giữ (HR <= 60 s, SpO2 <= 180 s) và nằm trong ngưỡng
// CANH BAO         số đang hiện vượt ngưỡng cảnh báo, hoặc không tiếp xúc / lỗi cảm biến
// NGUNG DI CHUYEN  có tiếp xúc nhưng chưa có số nào đạt (chuyển động, lệch kênh, đang khởi động...)
// Cổng chỉ dựa trên quang học không phân biệt được cử động tay với các tín hiệu hỏng khác.
enum OledStatus : uint8_t { OLED_MEASURING, OLED_ALERT, OLED_STILL };
static uint8_t oledShown = 0xFF;
// Quy tắc 2026-12-11: OLED giữ giá trị hợp lệ gần nhất đến khi có giá trị hợp lệ mới hơn (không giới hạn
// thời gian). Vẫn bị xóa khi mất tiếp xúc / bão hòa và theo quy tắc giảm SpO2, và dòng trạng thái
// nhắc giữ yên tay khi không có số mới nào được chấp nhận trong OLED_FRESH_MS.
static const uint32_t OLED_FRESH_MS = 60000;
// ► Có số HR / SpO2 đang giữ để hiện không (cảm biến còn chạy và vừa có mẫu trong 160 ms).
static bool oledHrHeld(uint32_t now) {
  return heldHrValid && maxOk && lastPpgMs && now - lastPpgMs <= 160;
}
static bool oledSpo2Held(uint32_t now) {
  return heldSpo2Valid && maxOk && lastPpgMs && now - lastPpgMs <= 160;
}
// Số lớn hiện gì: bản tổng hợp 1 phút gần nhất (giữ đến khi có phút tốt mới hơn thay),
// nếu không có thì là giá trị tức thời đang giữ. Ngoại lệ (2026-12-11, HR tăng sau khi nhảy bị che
// bởi bản tổng hợp cũ): HR tức thời mới hơn bản tổng hợp, không cũ quá OLED_LIVE_HR_MS và lệch
// ít nhất OLED_LIVE_HR_DIFF_X10 thì được hiện thay. Trả về false khi không có gì để hiện.
static const uint32_t OLED_LIVE_HR_MS = 20000;
static const uint16_t OLED_LIVE_HR_DIFF_X10 = 100;
static bool shownHr(uint32_t now, uint16_t *v, bool *summary) {
  *summary = minuteHrValid && maxOk;
  if (*summary && oledHrHeld(now) &&
      sw_minute_prefer_live(minuteHr, minuteHrMs, heldHr, heldHrMs, now, OLED_LIVE_HR_MS, OLED_LIVE_HR_DIFF_X10))
    *summary = false;
  if (*summary) { *v = minuteHr; return true; }
  if (oledHrHeld(now)) { *v = heldHr; return true; }
  return false;
}
static bool shownSpo2(uint32_t now, uint16_t *v, bool *summary) {
  *summary = minuteSpo2Valid && maxOk;
  if (*summary) { *v = minuteSpo2; return true; }
  if (oledSpo2Held(now)) { *v = heldSpo2; return true; }
  return false;
}
// ► Dòng trạng thái trên OLED: DANG DO (chưa có số), CANH BAO (HR < 50 hoặc > 100, SpO2 < 90),
//   hoặc nhắc NGUNG DI CHUYEN khi cử động làm hỏng phép đo.
static OledStatus oledStatus(uint32_t now) {
  if (!maxOk) return OLED_ALERT;
  uint32_t reason = sw_bench_spo2_get()->reason;
  // Không đeo sẽ đọc ra `weak` (DC IR ~5k, AC ~2), không phải `contact`: cũng là cảnh báo, không phải "ngừng di chuyển".
  if (reason == SW_BENCH_SPO2_CONTACT || reason == SW_BENCH_SPO2_CLIPPED || reason == SW_BENCH_SPO2_WEAK)
    return OLED_ALERT;
  uint16_t hrV = 0, spV = 0;
  bool sumH, sumS;
  bool hrShown = shownHr(now, &hrV, &sumH), spo2Shown = shownSpo2(now, &spV, &sumS);
  if ((spo2Shown && spV < ALERT_SPO2_BELOW_CENTI) ||
      (hrShown && (hrV < ALERT_HR_BELOW_X10 || hrV > ALERT_HR_ABOVE_X10)))
    return OLED_ALERT;
  bool recent = (heldHrValid && now - heldHrMs <= OLED_FRESH_MS) ||
                (heldSpo2Valid && now - heldSpo2Ms <= OLED_FRESH_MS);
  if ((hrShown || spo2Shown) && recent && !minuteDisturbed) return OLED_MEASURING;  // số cũ vẫn giữ, nhưng nhắc người đeo
  return OLED_STILL;
}

// ► Vẽ toàn bộ màn hình vào bộ đệm: số HR, số SpO2, dòng trạng thái.
static void oledCompose(uint32_t now) {
  uint16_t hrV = 0, spV = 0;
  bool hrSum, spSum;
  bool hrHeld = shownHr(now, &hrV, &hrSum), spo2Held = shownSpo2(now, &spV, &spSum);
  oledDrawnHr = hrV; oledDrawnHrOk = hrHeld;
  oledDrawnSpo2 = spV; oledDrawnSpo2Ok = spo2Held;
  static const char *const STATUS_TEXT[] = {"DANG DO", "CANH BAO", "NGUNG DI CHUYEN"};
  char v[24];
  oledShown = oledStatus(now);
  oled.clearBuffer();
  // Màn hai màu được lắp xoay ngược (U8G2_R2), nên dải kính vàng cố định (16 hàng) nằm ở
  // y logic 48..63: dòng trạng thái đặt ở đó, các con số nằm ở vùng màu xanh.
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 16, "HR");
  oled.drawStr(100, 16, "bpm");
  oled.drawStr(0, 40, "SpO2");
  oled.drawStr(100, 40, "%");
  if (hrSum) oled.drawStr(100, 28, "TB1p");       // số HR lớn là bản tổng hợp 1 phút
  else if (hrHeld && spSum) oled.drawStr(100, 28, "HRtt");  // HR tức thời cạnh SpO2 tổng hợp
  const char *text = STATUS_TEXT[oledShown];
  if (oledShown != OLED_MEASURING) {  // đảo màu thanh trạng thái để cảnh báo / nhắc dừng di chuyển nổi bật
    oled.drawBox(0, 51, 128, 13);
    oled.setDrawColor(0);
  }
  oled.drawStr((128 - 6 * (int)strlen(text)) / 2, 61, text);
  oled.setDrawColor(1);
  oled.setFont(u8g2_font_logisoso20_tr);
  snprintf(v, sizeof v, hrHeld ? "%u" : "--", (hrV + 5) / 10);
  oled.drawStr(40, 21, v);  // hàng 1..21
  snprintf(v, sizeof v, spo2Held ? "%u" : "--", (spV + 50) / 100);
  oled.drawStr(40, 45, v);  // hàng 25..45, tránh dải màu vàng
  oledPage = 0;
}

// ► Số hiện trên màn hình có thay đổi lớn không; có thì vẽ lại sớm, không đợi đủ 10 s.
static bool oledBigChange(uint32_t now) {
  uint16_t hrV = 0, spV = 0;
  bool hrSum, spSum;
  bool hrOk = shownHr(now, &hrV, &hrSum), spOk = shownSpo2(now, &spV, &spSum);
  if (hrOk != oledDrawnHrOk || spOk != oledDrawnSpo2Ok) return true;
  if (hrOk && (hrV > oledDrawnHr ? hrV - oledDrawnHr : oledDrawnHr - hrV) >= OLED_BIG_HR_X10) return true;
  return spOk && (spV > oledDrawnSpo2 ? spV - oledDrawnSpo2 : oledDrawnSpo2 - spV) >= OLED_BIG_SPO2_CENTI;
}

// ★★★ KHU V5: HIỆN MÀN HÌNH OLED ★★★
// Vẽ HR/SpO2 và trạng thái lên OLED của vòng tay.
// ► Cập nhật OLED: vẽ lại mỗi 10 s, hoặc sớm hơn khi trạng thái hay số đổi lớn.
//   Mỗi lần gọi chỉ gửi 1 trang 8 dòng điểm ảnh để không chặn việc đọc cảm biến quá lâu.
static void oledService(uint32_t now) {
  bool due = (int32_t)(now - oledNext) >= 0 || minuteRedraw;
  bool early = now - oledLast >= OLED_STATUS_MIN_MS && oledPage >= 8;
  bool changed = early && (oledStatus(now) != oledShown || oledBigChange(now));
  if ((due || changed) && oledPage >= 8) {
    oledNext = now + OLED_PERIOD_MS;
    oledLast = now;
    oledCompose(now);
    minuteRedraw = false;
  }
  if (oledPage < 8) {
    uint32_t t = micros();
    oled.updateDisplayArea(0, oledPage, 16, 1);
    t = micros() - t;
    if (t > oledPageMaxUs) oledPageMaxUs = t;
    if (++oledPage == 8) {
      uint16_t shown = 0;
      bool sum = false, has = shownHr(now, &shown, &sum);
      Serial.printf("OLED refresh status=%u hr=%s%u spo2=%s%u page_max_us=%lu hr_shown=%u src=%s\n",
                    oledShown, heldHrValid ? "" : "~", heldHrValid ? heldHr / 10 : 0,
                    heldSpo2Valid ? "" : "~", heldSpo2Valid ? heldSpo2 / 100 : 0,
                    (unsigned long)oledPageMaxUs, has ? (shown + 5) / 10 : 0,
                    has ? (sum ? "tb" : "live") : "none");
    }
  }
}

// Chẩn đoán reset (2026-12-11: "lâu lâu tự động reset"): nguyên nhân reset và bộ đếm khởi động
// lưu trong bộ nhớ RTC (còn qua reset phần mềm/watchdog/sụt áp, không còn khi mất điện) được in ra
// và hiện ở màn hình khởi động, để đọc được trên OLED cả khi không cắm USB.
RTC_NOINIT_ATTR static uint32_t bootMagic, bootCount;
// ► Đổi lý do khởi động lại của ESP32 thành chữ để in log.
static const char *resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_EXT: return "EXT";
    default: return "OTHER";
  }
}

// ► Chạy một lần khi cấp điện: khôi phục số từ RAM RTC, hiện màn hình khởi động, bật I2C
//   (SDA chân 0, SCL chân 1), cấu hình MAX30102, khởi tạo BLE tên "SW-WRIST" và bắt đầu phát.
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  Serial.begin(115200);
  delay(1500);
  Serial.println("SafeWear wrist RF8 (ESP32-C3 + MAX30102, 25 Hz / 200 pairs)");
  esp_reset_reason_t rr = esp_reset_reason();
  if (bootMagic != 0x5357424FUL || rr == ESP_RST_POWERON) { bootMagic = 0x5357424FUL; bootCount = 0; }
  bootCount++;
  Serial.printf("RESET reason=%s boot=%lu\n", resetName(rr), (unsigned long)bootCount);
  if (rr != ESP_RST_POWERON && rtcCheck == rtcWord(rtcHr, rtcSpo2)) {
    uint32_t t = millis();
    if (rtcHr && rtcHr <= 2500) { heldHr = rtcHr; heldHrMs = t; heldHrValid = true; }
    if (rtcSpo2 && rtcSpo2 <= 10000) { heldSpo2 = rtcSpo2; heldSpo2Ms = t; heldSpo2Valid = true; }
    Serial.printf("RESTORE hr=%u spo2=%u\n", rtcHr, rtcSpo2);
  }
  oled.begin();  // trước khi MAX30102 bắt đầu lấy mẫu: vẽ khung đầu tiên mất ~0,5 s
  oled.setContrast(128);
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 9, "SafeWear wrist");
  oled.drawStr(0, 30, "Giu yen tay de do");
  char rst[24];
  snprintf(rst, sizeof rst, "Reset %s #%lu", resetName(rr), (unsigned long)bootCount);
  oled.drawStr(0, 44, rst);
  oled.sendBuffer();
  oledNext = millis() + OLED_PERIOD_MS;
  oledLast = millis();
  sw_bench_spo2_init();
  sw_exposure_init(&exposure, millis());
  applyProfileLeds();
  // Cấu hình cũ của vòng tay: đỏ 0x20 / IR 0x18, đặt bởi sw_exposure_init.
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(5);
  maxOk = maxConfigure();
  Serial.printf("MAX30102 %s\n", maxOk ? "online" : "not found");
  maxRetry = millis();
  BLEDevice::init("SW-WRIST");
  adv = BLEDevice::getAdvertising();
  adv->setMinInterval(0xA0);  // 100 ms
  adv->setMaxInterval(0xA0);
}

// ► Lặp mãi:
//   - Lệnh qua USB: 'R' in dữ liệu thô 60 s, 'r' dừng, '0'..'5' chọn cặp dòng LED.
//   - Mỗi 20 ms: ppgPoll -> ppgCalculate -> minuteService -> oledService.
//   - Mỗi 1 s: advertise() phát gói BLE và nháy LED.
void loop() {
  static uint32_t nextPoll = 0, nextAdv = 0;
  uint32_t now = millis();
  if (Serial.available()) {
    int command = Serial.read();
    if (command == 'R') {
      rawUntil = now + 60000;
      rawDropped = 0;
      rawEnabled = true;
      Serial.println("RAW_START duration_ms=60000");
    } else if (command >= '0' && command < '0' + LED_PAIR_COUNT) {
      ledPair = command - '0';
      applyProfileLeds();
      maxOk = maxConfigure();  // xóa cửa sổ, lịch sử và giá trị đang giữ; chờ ổn định 500 ms
      maxRetry = millis();
      oledNext = millis();  // hiện số của cặp LED mới ngay lập tức
      Serial.printf("LEDPAIR %u red=0x%02X ir=0x%02X ok=%u\n", ledPair, exposure.red, exposure.ir, maxOk ? 1 : 0);
    } else if (command == 'r') {
      rawEnabled = false;
      Serial.printf("RAW_STOP dropped=%lu\n", (unsigned long)rawDropped);
    }
  }
  if ((int32_t)(now - nextPoll) >= 0) {
    nextPoll = now + 20;
    ppgPoll(now);
    ppgCalculate(millis());
    minuteService(millis());
    oledService(millis());  // tối đa một trang 8 điểm ảnh ngay sau một lần đọc FIFO
  }
  // Một lần tính có thể xong sau mốc thời gian đầu vòng lặp. Không bao giờ dùng mốc cũ hơn
  // để tính tuổi (số không dấu) của kết quả vừa công bố.
  now = millis();
  if ((int32_t)(now - nextAdv) >= 0) {
    nextAdv = now + 1000;
    advertise(now);
    digitalWrite(LED_PIN, LOW);
    delay(5);
    digitalWrite(LED_PIN, HIGH);
  }
  delay(2);
}
