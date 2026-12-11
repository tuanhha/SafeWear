#ifndef SAFEWEAR_OPTICAL_EXPOSURE_H
#define SAFEWEAR_OPTICAL_EXPOSURE_H
#include <stdint.h>
#define SW_EXPOSURE_MIN_LED 0x10U
#define SW_EXPOSURE_MAX_LED 0x44U
#define SW_EXPOSURE_STEP 8U
typedef struct { uint8_t red,ir,red_clip_streak,ir_clip_streak,have_good; uint32_t changes,last_change_ms,last_good_ms; } sw_exposure;
void sw_exposure_init(sw_exposure *state,uint32_t now);
void sw_exposure_note_good(sw_exposure *state,uint32_t candidate_ms);
/* Observe each fresh FIFO pair, excluding samples during LED settling. */
void sw_exposure_observe(sw_exposure *state,uint32_t red,uint32_t ir);
/* Monotonic reduction after three clipped samples, even without a full window.
 * Does not bypass acquisition invalidation or accept a clipped SpO2 value. */
int sw_exposure_relieve(const sw_exposure *state,uint32_t now,uint8_t *red,uint8_t *ir);
/* Pure bounded ordinary proposal. Caller commits the desired setting before
 * writes, verifies readback, and reapplies it through bus recovery on failure. */
int sw_exposure_propose(const sw_exposure *state,uint32_t now,int good,
                       uint32_t red_dc,uint32_t ir_dc,uint32_t red_ac_x100,
                       uint32_t ir_ac_x100,uint8_t *red,uint8_t *ir);
void sw_exposure_commit(sw_exposure *state,uint32_t now,uint8_t red,uint8_t ir);
#endif
