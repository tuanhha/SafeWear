/* Keep the old donor unchanged, but do not continue a wrist track when the
 * current window has no qualified ACF period. The old fallback could follow
 * an arbitrary nearby spectral peak and publish it as a fresh heart rate. */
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
