// SafeWear wrist (ESP32-C3 SuperMini + MAX30102).
// Acquisition adapted from node/src/sensors.c (rsecss/helmet aefdb2b,
// Apache-2.0). Earlier wrist acquisition: 200 Hz/average8 -> 25 pairs/s.
// Processing reuses the
// earlier 8 s RF/bandpass/spectral tracker and bounded candidate history.
// There is no wrist IMU; periodic motion can still defeat optical-only gates.
#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEAdvertising.h>
#include <U8g2lib.h>  // olikraus/U8g2 2.36.18, BSD-2-Clause
#include <math.h>
#include <esp_system.h>
#include <string.h>
#include "wrist_ble.h"

extern "C" {
#include "spo2_measurement.h"
#include "optical_exposure.h"
#include "minute_summary.h"
}

static const int SDA_PIN = 0, SCL_PIN = 1, LED_PIN = 8;  // SuperMini blue LED, active low
static const uint8_t MAX_ADDR = 0x57;
static const uint16_t UNKNOWN = 65535;
// Bounded exposure trial did not improve wrist coverage on 27 Nov. Keep the
// earlier fixed acquisition profile for the next comparison.
static const bool AUTO_EXPOSURE = false;
// LED current pairs for the LK87 sweep (ADC range fixed at 2048 nA; 0x20 = 6.4 mA, 0.2 mA/LSB).
// A doubled-current/4096 nA "bright" profile was tried on 2026-12-10 and gave fewer accepted
// windows with no accuracy gain, so it was dropped. USB '0'..'5' selects a pair and reconfigures
// the MAX30102 (window, history and held values reset). Index 0 is the default.
static const uint8_t LED_PAIRS[][2] = {
    {0x20, 0x18},  // 0: baseline, DC ~180k red / ~160k IR (about 65% of full scale)
    {0x18, 0x18},  // 1: red lowered
    {0x20, 0x10},  // 2: IR lowered
    {0x18, 0x12},  // 3: both lowered 25%
    {0x24, 0x1C},  // 4: both raised ~15%, DC estimate ~200k / ~185k (clip at 250k)
    {0x10, 0x0C},  // 5: half current
};
static const uint8_t LED_PAIR_COUNT = sizeof(LED_PAIRS) / sizeof(LED_PAIRS[0]);
static uint8_t ledPair = 0;
static void applyProfileLeds();

static bool maxOk = false, ppgGap = true;
static uint32_t maxRetry = 0, lastPpgMs = 0, maxActivityMs = 0;
static uint16_t ppgLost = 0;
static uint32_t totalSamples = 0, calculationUs = 0;
// The RF algorithm assumes FS = 25 Hz, but this MAX30102's oscillator runs ~3% fast
// (25.83-25.95 samples/s measured on 2026-12-10 logs), so its HR reads ~3% low.
// Measure the real rate from continuous FIFO reads and rescale HR (not SpO2: R is rate-free).
static uint32_t rateReadMs = 0, rateSpanMs = 0, rateSamples = 0;
static bool rateCounting = false;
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
// Workers rarely hold still long enough for a fresh SpO2. Advertise the last
// qualified value with its true age for up to this long (u16 ms on the wire);
// contact loss or a sensor fault drops it.
static const uint32_t SPO2_HOLD_MS = 60000;
// The OLED keeps the last valid HR/SpO2 with no time limit (see oledHrHeld); BLE keeps SPO2_HOLD_MS.
// User-requested wrist SpO2 offset (2026-12-11). Accepted wrist values read low against the LK87
// fingertip reference on 2026-12-10: -2.2 (n=15), -1.4 (n=8), about -5 (n=13); weighted mean -3.0.
// Calibrated only in the 95-99 % range: the offset is unverified for low SpO2.
// Gates and the drop detection keep working on the uncorrected algorithm value.
// SpO2 offset +2 (user 2026-12-11, was +3): with +3, 258/273 accepted windows sat at the 99 cap.
// HR offset +3 bpm (user 2026-12-11; was 0, then +2, +5): the LK87 comparison that set 0 was made
// before the enclosure and with the old (since replaced) sensor; re-validate on the new build.
static const uint16_t SPO2_OFFSET_CENTI = 200, SPO2_MAX_CENTI = 9900, HR_OFFSET_X10 = 30;
static uint16_t spo2Calibrated(uint32_t centi) {
  uint32_t v = centi + SPO2_OFFSET_CENTI;
  // Upper limit 99 % (user 2026-12-11): the offset must not push readings to 100 %.
  return (uint16_t)(v > SPO2_MAX_CENTI ? SPO2_MAX_CENTI : v);
}
// Alert limits for the OLED status: SITTING/REST profile (user 2026-12-11: only seated use for now;
// the wrist has no IMU, so it cannot tell activity). Screening defaults, not clinical limits:
//   HR  < 50 alert | 50-59 low-normal | 60-100 normal (AHA resting range) | > 100 alert at rest
//   SpO2 >= 95 normal | 90-94 watch | < 90 alert (hypoxemia; user chose the medical limits 2026-12-11)
// Activity-dependent zones need the chest IMU (VITAL_ALERT fusion uses HR > 120 when still).
static const uint16_t ALERT_SPO2_BELOW_CENTI = 9000, ALERT_HR_BELOW_X10 = 500, ALERT_HR_ABOVE_X10 = 1000;
static uint16_t heldSpo2 = UNKNOWN;
static uint32_t heldSpo2Ms = 0;
static bool heldSpo2Valid = false;
// Display only (BLE HR stays fresh-only): the last accepted HR, kept through motion for the same
// 60 s as SpO2 and shown with its age. Contact loss, clipping or a sensor fault drops it.
static uint16_t heldHr = UNKNOWN;
static uint32_t heldHrMs = 0;
static bool heldHrValid = false;
// Shown values survive a chip reset (USB port open, watchdog, flash-less soft reset; not power-off):
// mirrored into RTC memory after every calculation, restored at boot (user 2026-12-11: a reset
// "mat luon SpO2"). A check word rejects garbage after power-on.
RTC_NOINIT_ATTR static uint16_t rtcHr, rtcSpo2;
RTC_NOINIT_ATTR static uint32_t rtcCheck;
static uint32_t rtcWord(uint16_t h, uint16_t s) { return 0xA5C30000UL ^ ((uint32_t)h << 16) ^ s ^ 0x5A5AUL; }
static void rtcSave() {
  rtcHr = heldHrValid ? heldHr : 0;
  rtcSpo2 = heldSpo2Valid ? heldSpo2 : 0;
  rtcCheck = rtcWord(rtcHr, rtcSpo2);
}

static void applyProfileLeds() {
  exposure.red = LED_PAIRS[ledPair][0];
  exposure.ir = LED_PAIRS[ledPair][1];
}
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
static void ppgReset(uint32_t reason = SW_BENCH_SPO2_WARMUP) {
  lastPpgMs = 0;
  ppgGap = true;
  ppgInvalidate();
  // Held values survive a measurement restart (LED retune, FIFO overflow, bus/stale gap): the last
  // good value stays until a newer good value replaces it (user 2026-12-11). Only skin-contact loss,
  // clipping or drop evidence clear it (ppgCalculate).
  sw_bench_spo2_invalidate(reason);
}
static void ppgLoss(uint16_t n, uint32_t reason) {
  uint32_t t = (uint32_t)ppgLost + n;
  ppgLost = t > 65535 ? 65535 : t;
  ppgReset(reason);
}
static bool fifoReset() { return writeReg(0x04, 0) && writeReg(0x05, 0) && writeReg(0x06, 0); }
static bool maxConfigure() {
  uint8_t id = 0;
  if (!readRegs(0xFF, &id, 1) || id != 0x15) return false;
  bool ok = writeReg(0x09, 0x80) && writeReg(0x02, 0) && writeReg(0x03, 0) && fifoReset() &&
            writeReg(0x08, 0x80) &&                       // SMP_AVE 100 = average 16, no rollover
            writeReg(0x0A, 0x0F) &&                       // 2048 nA, SR 400 Hz, 411 us 18 bit -> 25 pairs/s
            writeReg(0x0C, exposure.red) && writeReg(0x0D, exposure.ir) &&
            writeReg(0x09, 0x03);                          // SpO2 mode
  uint8_t discard[2];
  if (ok) ok = readRegs(0x00, discard, 2);
  ppgReset();
  maxActivityMs = millis();
  settleUntil = maxActivityMs + 500;
  return ok;
}
static void ppgPush(uint32_t r, uint32_t ir) {
  if ((int32_t)(lastPpgMs - settleUntil) < 0) return;
  if (rawEnabled && (int32_t)(lastPpgMs - rawUntil) < 0) {
    char line[72];
    int n = snprintf(line, sizeof(line), "RAW %lu %lu %lu %lu\n",
                     (unsigned long)totalSamples, (unsigned long)lastPpgMs,
                     (unsigned long)r, (unsigned long)ir);
    // Diagnostics must not stall FIFO acquisition when the USB reader stops.
    if (Serial.availableForWrite() >= n) Serial.write((uint8_t *)line, n);
    else ++rawDropped;
  } else rawEnabled = false;
  sw_exposure_observe(&exposure, r, ir);
  if (lastPpgMs != rateReadMs) {  // first sample of a new FIFO read
    rateCounting = rateReadMs && lastPpgMs - rateReadMs < 500;
    if (rateCounting) rateSpanMs += lastPpgMs - rateReadMs;
    rateReadMs = lastPpgMs;
  }
  if (rateCounting) ++rateSamples;
  sw_bench_spo2_push(r, ir, lastPpgMs);
  ++totalSamples;
  lastIr = ir;
}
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
  // Commit before I2C writes: recovery must reapply the desired currents.
  sw_exposure_commit(&exposure, now, red, ir);
  ppgReset();  // keeps held values (see ppgReset)
  bool ok = writeReg(0x09, 0x83) && writeReg(0x0C, red) &&
            writeReg(0x0D, ir) && fifoReset() && writeReg(0x09, 0x03) &&
            readRegs(0x0C, actual, 2) && actual[0] == red && actual[1] == ir;
  settleUntil = millis() + 500;
  Serial.printf("EXPOSURE red=%u ir=%u changes=%lu verified=%u\n", red, ir,
                (unsigned long)exposure.changes, ok ? 1 : 0);
  return ok;
}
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
// HR during arm motion: the spectral tracker keeps reporting a rate from motion-dominated windows,
// and those read low (2026-12-10 logs: motion windows HR median 69-72 vs 78-81 at rest, IR AC
// 6-10x the resting level). Without an IMU the wrist cannot measure HR while the arm moves, so such
// windows publish no new HR. restIrAcX100 tracks IR AC of accepted (still) windows; a window whose
// IR AC exceeds 3x that is treated as motion even after the library's surge ring adapts to it.
// Learning is asymmetric (2026-12-11): it falls fast and rises slowly, so the large amplitude while
// the band is being put on (log c3-ntfy-20261210T200431Z: IR AC 2240 at fit-on, ~60 seated) cannot
// become the resting level; before, the first accepted window seeded it whatever its size.
static float restIrAcX100 = 0;
static void restIrAcLearn(uint32_t ac) {
  if (!ac) return;
  if (restIrAcX100 <= 0) restIrAcX100 = ac;
  else if (ac < restIrAcX100) restIrAcX100 = 0.5f * restIrAcX100 + 0.5f * ac;
  else restIrAcX100 = 0.95f * restIrAcX100 + 0.05f * ac;
}
static bool irAcAbnormal(const sw_bench_spo2_result *s) {
  return restIrAcX100 > 0 && s->ir_ac_x100 > 3.0f * restIrAcX100;
}
// Motion hold-off (2026-12-11): an HR window is ~8 s of samples, so for 8 s after a motion window
// it still holds the motion tail. Serial 03:49 showed live HR 63-66 right after motion (IR AC
// 150-270, then 53 < 3x rest) while the real HR was 77-80.
static const uint32_t HR_MOTION_HOLDOFF_MS = 8000;
static uint32_t lastMotionMs = 0;
static bool hrWindowUsable(const sw_bench_spo2_result *s, uint32_t now) {
  if (s->reason == SW_BENCH_SPO2_MOTION || irAcAbnormal(s)) {
    lastMotionMs = now ? now : 1;
    return false;
  }
  return !lastMotionMs || now - lastMotionMs >= HR_MOTION_HOLDOFF_MS;
}
// SpO2 changes over tens of seconds, not from one 1 s window to the next (user 2026-12-11). So:
// - a new SpO2 is accepted only after SPO2_SETTLE_MS of continuous wear and with a normal IR AC
//   (fit-on windows read 92-93 shown while settled ones read 95.6-97 in the same log);
// - the hold is dropped only on SPO2_DROP_CONFIRM drop-evidence calculations with normal IR AC
//   within SPO2_DROP_WINDOW_MS (one `confirm_change` during arm motion at 115.9 s wiped a held value).
// Trade-off: a real drop during arm motion shows up later, once the arm is still.
static const uint32_t SPO2_SETTLE_MS = 30000, SPO2_DROP_WINDOW_MS = 15000;
static const uint8_t SPO2_DROP_CONFIRM = 3;
static uint32_t wornSinceMs = 0, spo2DropFirstMs = 0;
static uint8_t spo2DropN = 0;
static bool spo2WindowUsable(const sw_bench_spo2_result *s, uint32_t now) {
  if (!wornSinceMs || now - wornSinceMs < SPO2_SETTLE_MS) return false;
  return !irAcAbnormal(s);
}
// Edge summary over a SLIDING 60 s window, recomputed every 10 s (user 2026-12-11: the fixed
// 1-minute block kept e.g. 82/99 on screen for minutes). The window is 6 slots of 10 s; each slot
// keeps its accepted HR / SpO2 values and its calculation / `aperiodic` counts. A slot with >= 45 %
// aperiodic calculations (warm-up excluded) is "disturbed" and its values are left out; the rest
// are reduced robustly (median, MAD outlier rejection, mean of the rest). HR needs >= 10 accepted
// values in the window, SpO2 >= 1 (each already passed the correlation, ratio and drop gates).
// Not enough values -> the previous good summary stays. 45 %: seated run 2026-12-11, bad minutes
// 46-75 %, clean 16-44 % (thin margin, measured per minute, not per 10 s slot: re-validate).
// BLE keeps a 60 s cadence (chest fusion treats each summary as one minute).
static const uint32_t SUMMARY_STEP_MS = 10000, BLE_MINUTE_MS = 60000;
static const uint8_t SUMMARY_SLOTS = 6, SLOT_CAP = 16;
static const uint8_t MINUTE_HR_MIN = 10, MINUTE_SPO2_MIN = 1, MINUTE_DISTURBED_PCT = 45;
struct SummarySlot { uint16_t hr[SLOT_CAP], sp[SLOT_CAP]; uint8_t hrN, spN, calcs, aper; bool disturbed; };
static SummarySlot slots[SUMMARY_SLOTS];
static uint8_t slotCur = 0, minuteHrUsed = 0, minuteSpo2Used = 0;
static uint32_t minuteStartMs = 0, minuteHrMs = 0, minuteSpo2Ms = 0;
static uint16_t minuteHr = SW_MINUTE_UNKNOWN, minuteSpo2 = SW_MINUTE_UNKNOWN;
static bool minuteHrValid = false, minuteSpo2Valid = false, minuteRedraw = false;
static bool minuteDisturbed = false;  // the latest 10 s slot was disturbed (status line)
static uint16_t bleMinHr = SW_MINUTE_UNKNOWN, bleMinSpo2 = SW_MINUTE_UNKNOWN;
static uint32_t bleMinHrMs = 0, bleMinSpo2Ms = 0, bleMinuteMs = 0;
static bool bleMinHrValid = false, bleMinSpo2Valid = false;
static void summaryClear() { memset(slots, 0, sizeof slots); minuteDisturbed = false; }
static void summaryPushHr(uint16_t v) { SummarySlot &c = slots[slotCur]; if (c.hrN < SLOT_CAP) c.hr[c.hrN++] = v; }
static void summaryPushSpo2(uint16_t v) { SummarySlot &c = slots[slotCur]; if (c.spN < SLOT_CAP) c.sp[c.spN++] = v; }
static void summaryCount(bool aperiodic) {
  SummarySlot &c = slots[slotCur];
  if (c.calcs < 255) c.calcs++;
  if (aperiodic && c.aper < 255) c.aper++;
}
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
  if (!bleMinuteMs || now - bleMinuteMs >= BLE_MINUTE_MS) {  // one summary per minute for the chest
    bleMinuteMs = now ? now : 1;
    // publish the latest window only if it was computed within this minute (else: none, age 255)
    bleMinHrValid = minuteHrValid && now - minuteHrMs < BLE_MINUTE_MS;
    bleMinHr = minuteHr; bleMinHrMs = minuteHrMs;
    bleMinSpo2Valid = minuteSpo2Valid && now - minuteSpo2Ms < BLE_MINUTE_MS;
    bleMinSpo2 = minuteSpo2; bleMinSpo2Ms = minuteSpo2Ms;
  }
  slotCur = (uint8_t)((slotCur + 1) % SUMMARY_SLOTS);
  memset(&slots[slotCur], 0, sizeof slots[slotCur]);
  minuteStartMs = now;
  minuteRedraw = true;  // show the new summary at the next OLED slot
}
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
        s->reason == SW_BENCH_SPO2_WEAK) wornSinceMs = 0;  // not on the skin: settle again
    else if (!wornSinceMs) wornSinceMs = now ? now : 1;
  }
  if (!tuneExposure(millis())) {
    maxOk = false;
    maxRetry = millis();
    ppgLoss(1, SW_BENCH_SPO2_BUS);
    return;
  }
  ppgInvalidate();
  bool hrUsable = hrWindowUsable(s, now);  // evaluated every pass so motion is always recorded
  if (s->hr_valid && s->hr_bpm <= 6553 && now - s->hr_result_ms <= 2000 && hrUsable) {
    // HR offset: see HR_OFFSET_X10 (+3 by user choice; the old-sensor seated run had clean minutes
    // within -0.7..+1.1 bpm of LK87 with offset 0).
    hr = (uint16_t)(s->hr_bpm * 10 * sampleRateHz() / 25.0f + 0.5f) + HR_OFFSET_X10;
    hrMs = s->hr_result_ms;
    hrValid = true;
    heldHr = hr;
    heldHrMs = hrMs;
    heldHrValid = true;
    if (s->calculations != before) summaryPushHr(hr);
  }
  if (s->valid && s->centi_percent <= 10000 && now - s->result_ms <= 2000 && spo2WindowUsable(s, now)) {
    if (s->calculations != before) spo2DropN = 0;  // a fresh accepted value cancels pending drop evidence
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
    minuteHrValid = minuteSpo2Valid = false;  // no skin contact: do not keep showing a summary
    bleMinHrValid = bleMinSpo2Valid = false;
    summaryClear();  // values from before re-wear must not mix into the next window
    restIrAcX100 = 0;  // re-worn sensor: relearn the resting pulse amplitude
    spo2DropN = 0;
  }
  // Never keep showing an old normal value against evidence of a real drop:
  // withheld candidates below the held value (jump gate) or with R >= 1 drop the hold,
  // once SPO2_DROP_CONFIRM of them with normal IR AC arrive within SPO2_DROP_WINDOW_MS.
  // Motion-only withholding keeps it, since that is what it is for.
  // The 1-minute summary is now kept until replaced, so the same evidence withdraws it too.
  bool dropEvidence = s->calculations != before && !irAcAbnormal(s) &&
      (s->reason == SW_BENCH_SPO2_RATIO_HIGH ||
       // the library's low line (90 %) is on the raw value; with the offset only an
       // alert-level candidate (< 90 % shown) counts as drop evidence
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
  return a > 65534U ? 65534U : (uint16_t)a;  // 65535 is UNKNOWN on the wire
}

static void advertise(uint32_t now) {
  bool fresh = maxOk && lastPpgMs && now - lastPpgMs <= 160;
  bool hv = hrValid && fresh && now - hrMs <= 2000;
  bool sv = spo2Valid && fresh && now - spo2Ms <= 2000;
  bool held = heldSpo2Valid && fresh && now - heldSpo2Ms <= SPO2_HOLD_MS;
  uint8_t m[WRIST_ADV_LEN] = {0xFF, 0xFF, 'H', WRIST_ADV_VERSION};
  put16(m + 4, ++advSeq);
  // Bytes 6-13 carry exactly what the OLED big numbers show (user 2026-12-11: web must match
  // the wrist), with the true age of that value; the 1-minute summary stays in bytes 19-24.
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
  // 1-minute summary for the chest's fusion; withdrawn on contact loss like the hold.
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
  // Serial spo2= stays fresh-only (<=2 s) for the bench tools; hold= is what BLE carries.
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

// OLED 0.96" SSD1306 on its own pins (software I2C, the C3 has one I2C controller used by the
// MAX30102). Refreshed every 15 s, and sooner (at most every 3 s) when the measurement status
// changes, so the "hold still" prompt follows the signal. Otherwise left static, so the display
// bus is quiet while the PPG is sampled. A redraw is sent one 8-pixel page per loop pass (~60 ms
// each) so the MAX30102 FIFO is still polled well inside the 160/200 ms freshness limits.
static const int OLED_SDA = 3, OLED_SCL = 4;
static const uint32_t OLED_PERIOD_MS = 10000, OLED_STATUS_MIN_MS = 3000;  // 10 s: user 2026-12-11 (was 15 s)
static U8G2_SSD1306_128X64_NONAME_F_SW_I2C oled(U8G2_R2, OLED_SCL, OLED_SDA, U8X8_PIN_NONE);
static uint8_t oledPage = 8;  // 8 = nothing pending
static uint32_t oledNext = 0, oledLast = 0, oledPageMaxUs = 0;
// Early redraw on a big change (user 2026-12-11): the periodic redraw is 10 s, but when the value the
// screen would show differs from what is drawn by >= 10 bpm / >= 2 % SpO2, or a value appears or is
// cleared, redraw at once (rate-limited like a status change). Values are chosen as before.
static const uint16_t OLED_BIG_HR_X10 = 100, OLED_BIG_SPO2_CENTI = 200;
static uint16_t oledDrawnHr = 0, oledDrawnSpo2 = 0;
static bool oledDrawnHrOk = false, oledDrawnSpo2Ok = false;

// Display status, three states only (user request 2026-12-11):
//  DANG DO          a fresh or held (HR <= 60 s, SpO2 <= 180 s) reading is on screen and in range
//  CANH BAO         a shown reading is outside the alert limits, or no contact / sensor fault
//  NGUNG DI CHUYEN  contact present but nothing accepted (motion, mismatch, warmup...)
// Optical-only gates cannot tell arm motion from other unusable signal.
enum OledStatus : uint8_t { OLED_MEASURING, OLED_ALERT, OLED_STILL };
static uint8_t oledShown = 0xFF;
// User rule 2026-12-11: the OLED keeps the last valid value until a newer valid one arrives (no
// time limit). It is still cleared on contact loss / clipping and by the SpO2 drop rules, and the
// status bar asks for a still arm once nothing new was accepted for OLED_FRESH_MS.
static const uint32_t OLED_FRESH_MS = 60000;
static bool oledHrHeld(uint32_t now) {
  return heldHrValid && maxOk && lastPpgMs && now - lastPpgMs <= 160;
}
static bool oledSpo2Held(uint32_t now) {
  return heldSpo2Valid && maxOk && lastPpgMs && now - lastPpgMs <= 160;
}
// What the big numbers show: the last 1-minute summary (kept until a newer good minute replaces
// it), otherwise the live held value. Exception (user 2026-12-11, HR rise after jumping was hidden
// behind the old summary): a live HR newer than the summary, at most OLED_LIVE_HR_MS old and at
// least OLED_LIVE_HR_DIFF_X10 away from it is shown instead. Returns false when nothing to show.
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
static OledStatus oledStatus(uint32_t now) {
  if (!maxOk) return OLED_ALERT;
  uint32_t reason = sw_bench_spo2_get()->reason;
  // Not worn reads as `weak` (IR DC ~5k, AC ~2), not `contact`: also an alert, not "stop moving".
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
  if ((hrShown || spo2Shown) && recent && !minuteDisturbed) return OLED_MEASURING;  // older values stay, but ask
  return OLED_STILL;
}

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
  // The two-colour panel is mounted rotated (U8G2_R2), so its fixed yellow glass band
  // (16 rows) is logical y 48..63: the status bar goes there, readings stay in the blue area.
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 16, "HR");
  oled.drawStr(100, 16, "bpm");
  oled.drawStr(0, 40, "SpO2");
  oled.drawStr(100, 40, "%");
  if (hrSum) oled.drawStr(100, 28, "TB1p");       // HR big number is the 1-minute summary
  else if (hrHeld && spSum) oled.drawStr(100, 28, "HRtt");  // live HR next to a summary SpO2
  const char *text = STATUS_TEXT[oledShown];
  if (oledShown != OLED_MEASURING) {  // inverted bar so alert / stop-moving stands out
    oled.drawBox(0, 51, 128, 13);
    oled.setDrawColor(0);
  }
  oled.drawStr((128 - 6 * (int)strlen(text)) / 2, 61, text);
  oled.setDrawColor(1);
  oled.setFont(u8g2_font_logisoso20_tr);
  snprintf(v, sizeof v, hrHeld ? "%u" : "--", (hrV + 5) / 10);
  oled.drawStr(40, 21, v);  // rows 1..21
  snprintf(v, sizeof v, spo2Held ? "%u" : "--", (spV + 50) / 100);
  oled.drawStr(40, 45, v);  // rows 25..45, clear of the yellow band
  oledPage = 0;
}

static bool oledBigChange(uint32_t now) {
  uint16_t hrV = 0, spV = 0;
  bool hrSum, spSum;
  bool hrOk = shownHr(now, &hrV, &hrSum), spOk = shownSpo2(now, &spV, &spSum);
  if (hrOk != oledDrawnHrOk || spOk != oledDrawnSpo2Ok) return true;
  if (hrOk && (hrV > oledDrawnHr ? hrV - oledDrawnHr : oledDrawnHr - hrV) >= OLED_BIG_HR_X10) return true;
  return spOk && (spV > oledDrawnSpo2 ? spV - oledDrawnSpo2 : oledDrawnSpo2 - spV) >= OLED_BIG_SPO2_CENTI;
}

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

// Reset diagnosis (user 2026-12-11: "lau lau tu dong reset"): the reset cause and a boot counter
// kept in RTC memory (survives software/watchdog/brownout resets, not power-off) are printed and
// shown on the boot screen, so a reset away from USB can still be read off the OLED.
RTC_NOINIT_ATTR static uint32_t bootMagic, bootCount;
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
  oled.begin();  // before the MAX30102 starts sampling: the full first frame takes ~0.5 s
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
  // Earlier wrist profile: red 0x20 / IR 0x18, set by sw_exposure_init.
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
      maxOk = maxConfigure();  // resets window, history and held values; 500 ms settle
      maxRetry = millis();
      oledNext = millis();  // show the new pair number right away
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
    oledService(millis());  // at most one 8-pixel page right after a FIFO poll
  }
  // A calculation may finish after the loop's initial timestamp. Never use
  // an earlier timestamp to compute unsigned ages of newly published results.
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
