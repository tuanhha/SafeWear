#ifndef SW_MINUTE_SUMMARY_H
// ========================================================================
// TỔNG QUAN: rút gọn bền vững cho bản tổng hợp 1 phút
// sw_minute_robust: trung vị -> MAD (độ lệch tuyệt đối trung vị) -> bỏ giá trị lệch quá
// max(tol, 3*1,4826*MAD) -> trung bình phần còn lại.
// sw_minute_prefer_live: khi nào hiện số tức thời thay cho số tổng hợp (HR đổi nhanh).
// ========================================================================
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

// Lấy trung vị, bỏ các giá trị lệch quá max(tol, 3 * 1,4826 * MAD) so với trung vị,
// rồi trả trung bình (làm tròn) phần còn lại. *used = số giá trị được giữ. n == 0 -> SW_MINUTE_UNKNOWN.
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
  uint32_t limit = (mad * 4448U + 500U) / 1000U;  // 3 * 1,4826 * MAD
  if (limit < tol) limit = tol;
  uint32_t sum = 0;
  uint8_t kept = 0;
  for (uint8_t i = 0; i < n; i++) {
    uint32_t dev = v[i] > med ? v[i] - med : med - v[i];
    if (dev <= limit) { sum += v[i]; kept++; }
  }
  if (kept == 0) return SW_MINUTE_UNKNOWN;  // phòng thủ: ngưỡng luôn >= khoảng cách của các giá trị ở giữa
  if (used) *used = kept;
  return (uint16_t)((sum + kept / 2U) / kept);
}

// Quy tắc hiển thị (2026-12-11): hiện giá trị tức thời thay cho số tổng hợp phút khi giá trị tức thời
// đo sau khi phút đó đóng, không cũ hơn fresh_ms và chênh với số tổng hợp ít nhất diff
// (ví dụ HR tăng sau vận động trong khi phút bị nhiễu không ra được số tổng hợp mới).
// Phép tính millis an toàn khi tràn vòng. Không có số tổng hợp -> dùng giá trị tức thời (1).
static inline int sw_minute_prefer_live(uint16_t summary, uint32_t summary_ms, uint16_t live,
                                        uint32_t live_ms, uint32_t now, uint32_t fresh_ms, uint16_t diff) {
  if (summary == SW_MINUTE_UNKNOWN) return 1;
  if ((int32_t)(live_ms - summary_ms) <= 0) return 0;
  if (now - live_ms > fresh_ms) return 0;
  uint16_t d = (uint16_t)(live > summary ? live - summary : summary - live);
  return d >= diff;
}

#endif
