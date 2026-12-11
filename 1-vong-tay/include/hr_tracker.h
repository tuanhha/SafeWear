#ifndef SAFEWEAR_HR_TRACKER_H
#define SAFEWEAR_HR_TRACKER_H

#include <stdint.h>

/* Spectral HR tracker for wrist PPG without a motion reference. The idea of
 * choosing the spectral peak nearest the previous estimate follows published
 * peak-tracking methods (e.g. SPECMAR, arXiv:1810.06196); implementation is
 * SafeWear's own. It cannot reject motion that is present before tracking
 * starts: initialisation needs the ACF HR and the strongest peak to agree. */
#define SW_HR_TRACK_MIN_BPM 40U
#define SW_HR_TRACK_MAX_BPM 180U
#define SW_HR_TRACK_AGREE_BPM 6U
#define SW_HR_TRACK_SEARCH_BPM 12U
#define SW_HR_TRACK_RESYNC_BPM 25U
#define SW_HR_TRACK_MIN_RELATIVE 0.04f
#define SW_HR_TRACK_TIMEOUT_MS 10000U

void sw_hr_tracker_reset(void);
/* filtered: 200 bandpassed IR samples at 25 Hz. acf_bpm: periodicity HR or 0.
 * Returns the tracked HR in bpm, or 0 when no reliable candidate exists. */
uint32_t sw_hr_tracker_update(const float *filtered, uint32_t acf_bpm, uint32_t now);

#endif
