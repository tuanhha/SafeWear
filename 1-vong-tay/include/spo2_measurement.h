#ifndef SAFEWEAR_SPO2_MEASUREMENT_H
#define SAFEWEAR_SPO2_MEASUREMENT_H

#include <stdint.h>

#define SW_BENCH_SPO2_UNKNOWN UINT32_MAX
#define SW_BENCH_SPO2_SAMPLES 200U
/* Wrist bench 29 Oct: a red-only AC rise passed RF's 0.8 gate at corr 0.81-0.87
 * and showed 72% against LK87 98%. Good segments were 0.93-0.96. */
#define SW_BENCH_SPO2_MIN_CORRELATION 0.90f
/* Candidates further than this from the running median wait for confirmation;
 * REANCHOR_COUNT mutually consistent ones replace the median, so a sustained
 * real change is shown after a few seconds instead of being suppressed. */
#define SW_BENCH_SPO2_JUMP_CENTI 300U
#define SW_BENCH_SPO2_REANCHOR_COUNT 4U
/* Wrist C3 27 Nov: IR AC rose ~3x within 5 s; the motion-driven candidates were
 * correlated (0.96) and mutually consistent, so 57-59% passed both gates above.
 * Withhold SpO2 while IR AC exceeds FACTOR x the smallest of the last WINDOWS
 * calculations. Over 93 older captures this withheld 5.4% of shown values. */
#define SW_BENCH_SPO2_SURGE_WINDOWS 10U
#define SW_BENCH_SPO2_SURGE_MIN 3U
#define SW_BENCH_SPO2_SURGE_FACTOR 2.0f
/* Red AC about equal to IR AC (R near 1) is the motion signature here: every
 * accepted C3 value with R >= 1 on 27 Nov (57-59%, 74-75%) followed movement or
 * boot settling, normal accepted R was 0.22-0.80, and all 80 STM32 shown values
 * <= 80% were against LK87 98-99%. Trade-off accepted by the user: a genuine
 * SpO2 below about 80% (R >= 1.0) is withheld, not shown. */
#define SW_BENCH_SPO2_MAX_RATIO 1.0f
/* A real desaturation descends through intermediate values; every false low
 * seen so far appeared as a step (97 -> 58, 97 -> 80) or with no prior value
 * (74% at boot). Below LOW_CENTI a candidate must be reachable from the last
 * accepted candidate (kept ANCHOR_MS) by at most max(DROP_STEP, DROP_RATE per
 * elapsed second). Over 93 STM32 captures this withheld 80/80 shown values
 * <= 80% (LK87 98-99%); a 5-point step let 6 through. A descent that passes
 * this rule may go below 80% even with R >= 1, so a real, gradual drop is shown
 * instead of blanked. Limit: an abrupt real drop, or one with no anchor (e.g.
 * low already at power-on), stays withheld as LOW_UNCONFIRMED. */
#define SW_BENCH_SPO2_LOW_CENTI 9000U
#define SW_BENCH_SPO2_DROP_STEP_CENTI 400U
#define SW_BENCH_SPO2_DROP_RATE_CENTI_S 100U
#define SW_BENCH_SPO2_ANCHOR_MS 60000U

enum {
 SW_BENCH_SPO2_WARMUP = 1,
 SW_BENCH_SPO2_CONTACT = 2,
 SW_BENCH_SPO2_CLIPPED = 3,
 SW_BENCH_SPO2_UPPER_BITS = 4,
 SW_BENCH_SPO2_QUALITY = 5,
 SW_BENCH_SPO2_ALGORITHM = 6,
 SW_BENCH_SPO2_STALE = 7,
 SW_BENCH_SPO2_BUS = 8,
 SW_BENCH_SPO2_OVERFLOW = 9,
 SW_BENCH_SPO2_VALID = 10,
 SW_BENCH_SPO2_APERIODIC = 11,
 SW_BENCH_SPO2_WEAK = 12,
 SW_BENCH_SPO2_CORRELATION = 13,
 SW_BENCH_SPO2_JUMP = 14,
 SW_BENCH_SPO2_MOTION = 15,
 SW_BENCH_SPO2_RATIO_HIGH = 16,
 SW_BENCH_SPO2_LOW_UNCONFIRMED = 17
};

typedef struct {
 uint32_t percent, valid, reason, window_samples;
 uint32_t calculations, quality_rejections, last_calculation_ms, result_ms;
 uint32_t centi_percent, ratio_ppm;
 uint32_t correlation_ppm, periodicity_ppm, hr_bpm, raw_centi, median_count, mad_centi;
 uint32_t red_dc,ir_dc,red_ac_x100,ir_ac_x100,red_cv_ppm,ir_cv_ppm,weak_rejections;
 uint32_t hr_valid,hr_result_ms;
} sw_bench_spo2_result;

/* One instance: the reused Maxim algorithm also uses static scratch arrays.
 * Input is unmasked raw 18-bit words at 25 paired samples/s. No IMU gate. */
void sw_bench_spo2_init(void);
void sw_bench_spo2_invalidate(uint32_t reason);
void sw_bench_spo2_push(uint32_t red, uint32_t ir, uint32_t now);
void sw_bench_spo2_poll(uint32_t now);
const sw_bench_spo2_result *sw_bench_spo2_get(void);

#endif
