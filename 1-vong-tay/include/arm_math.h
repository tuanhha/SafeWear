/* Minimal scalar CMSIS DF2T ABI for ESP32-C3 (RISC-V), not the ARM intrinsics
 * header. Matches the existing host-tested ABI; the Apache-2.0 scalar filter
 * source is compiled unchanged. Do not define ARM_MATH_CM7 on this target. */
#ifndef SW_WRIST_SCALAR_CMSIS_H
#define SW_WRIST_SCALAR_CMSIS_H
#include <stdint.h>
#define LOW_OPTIMIZATION_ENTER
#define LOW_OPTIMIZATION_EXIT
typedef float float32_t;
typedef struct {
    uint8_t numStages;
    float32_t *pState;
    float32_t *pCoeffs;
} arm_biquad_cascade_df2T_instance_f32;
void arm_biquad_cascade_df2T_f32(const arm_biquad_cascade_df2T_instance_f32 *,
                              float32_t *, float32_t *, uint32_t);
#endif
