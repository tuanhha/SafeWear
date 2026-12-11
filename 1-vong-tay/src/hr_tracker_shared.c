// TỔNG QUAN: lớp bọc bộ bám HR. Nạp hr_tracker_donor.c dưới tên khác, rồi thêm quy tắc:
// thuật toán tự tương quan không ra HR (acf = 0) thì đặt lại bộ bám, tránh bám nhầm nhiễu.
#define sw_hr_tracker_update sw_hr_tracker_update_portable
#include "hr_tracker_donor.c"
#undef sw_hr_tracker_update

uint32_t sw_hr_tracker_update(const float *filtered, uint32_t acf_bpm, uint32_t now) {
  if (!acf_bpm) {
    sw_hr_tracker_reset();
    return 0;
  }
  return sw_hr_tracker_update_portable(filtered, acf_bpm, now);
}
