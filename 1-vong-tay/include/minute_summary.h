// Robust per-minute summary of accepted wrist readings (edge processing, 2026-12-11).
// Plain C so the host test can compile it with zig cc.
#ifndef SW_MINUTE_SUMMARY_H
#define SW_MINUTE_SUMMARY_H
#include <stdint.h>

#define SW_MINUTE_CAP 96U
#define SW_MINUTE_UNKNOWN 0xFFFFU

static inline void sw_minute_sort(uint16_t *v, uint8_t n) {
  for (uint8_t i = 1; i < n; i++) {
    uint16_t x = v[i];
    uint8_t j = i;
    for (; j > 0 && v[j - 1] > x; j--) v[j] = v[j - 1];
    v[j] = x;
  }
}

// Median of the values, then drop outliers farther than max(tol, 3 * 1.4826 * MAD) from it and
// return the rounded mean of the rest. *used gets the number kept. n == 0 -> SW_MINUTE_UNKNOWN.
static inline uint16_t sw_minute_robust(const uint16_t *in, uint8_t n, uint16_t tol, uint8_t *used) {
  uint16_t v[SW_MINUTE_CAP], d[SW_MINUTE_CAP];
  if (used) *used = 0;
  if (!in || n == 0) return SW_MINUTE_UNKNOWN;
  if (n > SW_MINUTE_CAP) n = SW_MINUTE_CAP;
  for (uint8_t i = 0; i < n; i++) v[i] = in[i];
  sw_minute_sort(v, n);
  uint32_t med = (n & 1U) ? v[n / 2] : ((uint32_t)v[n / 2 - 1] + v[n / 2] + 1U) / 2U;
  for (uint8_t i = 0; i < n; i++) d[i] = (uint16_t)(v[i] > med ? v[i] - med : med - v[i]);
  sw_minute_sort(d, n);
  uint32_t mad = (n & 1U) ? d[n / 2] : ((uint32_t)d[n / 2 - 1] + d[n / 2] + 1U) / 2U;
  uint32_t limit = (mad * 4448U + 500U) / 1000U;  // 3 * 1.4826 * MAD
  if (limit < tol) limit = tol;
  uint32_t sum = 0;
  uint8_t kept = 0;
  for (uint8_t i = 0; i < n; i++) {
    uint32_t dev = v[i] > med ? v[i] - med : med - v[i];
    if (dev <= limit) { sum += v[i]; kept++; }
  }
  if (kept == 0) return SW_MINUTE_UNKNOWN;  // defensive: limit >= distance of the middle values
  if (used) *used = kept;
  return (uint16_t)((sum + kept / 2U) / kept);
}

// Display rule (2026-12-11): show the live value instead of the minute summary when the live value
// was measured after that minute closed, is at most fresh_ms old, and differs from the summary by at
// least diff (e.g. HR rising after exercise while the disturbed minute produced no new summary).
// Millis arithmetic is wrap-safe. No summary -> live (1).
static inline int sw_minute_prefer_live(uint16_t summary, uint32_t summary_ms, uint16_t live,
                                        uint32_t live_ms, uint32_t now, uint32_t fresh_ms, uint16_t diff) {
  if (summary == SW_MINUTE_UNKNOWN) return 1;
  if ((int32_t)(live_ms - summary_ms) <= 0) return 0;
  if (now - live_ms > fresh_ms) return 0;
  uint16_t d = (uint16_t)(live > summary ? live - summary : summary - live);
  return d >= diff;
}

#endif
