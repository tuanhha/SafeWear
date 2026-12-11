#ifndef SAFEWEAR_HR_TRACKER_H
#define SAFEWEAR_HR_TRACKER_H

#include <stdint.h>

#define SW_HR_TRACK_MIN_BPM 40U
#define SW_HR_TRACK_MAX_BPM 180U
#define SW_HR_TRACK_AGREE_BPM 6U
#define SW_HR_TRACK_SEARCH_BPM 12U
#define SW_HR_TRACK_RESYNC_BPM 25U
#define SW_HR_TRACK_MIN_RELATIVE 0.04f
#define SW_HR_TRACK_TIMEOUT_MS 10000U

void sw_hr_tracker_reset(void);
/* filtered: 200 mẫu IR đã lọc thông dải, 25 Hz. acf_bpm: HR theo tự tương quan hoặc 0.
 * Trả về HR đang bám (bpm), hoặc 0 khi không có ứng viên tin cậy. */
uint32_t sw_hr_tracker_update(const float *filtered, uint32_t acf_bpm, uint32_t now);

#endif
