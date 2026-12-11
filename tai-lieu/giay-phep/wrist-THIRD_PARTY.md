# Wrist processing dependencies

The ESP32-C3 target reuses the existing portable processing implementation under
`../stm32-max30102-libdriver/Core` without changing those shared files.

* RF pulse-oximetry algorithm: Robert Fraczkiewicz, upstream
  https://github.com/aromring/MAX30102_by_RF at
  `553ba61952012ad6e895532bb2bfda0e790a3beb`. Original permissive copyright and
  permission notices remain in the shared C/header and unmodified donors under
  `../../third_party/max30102-rf`. SafeWear's existing adaptation includes the
  200-sample window, signal gates, period search correction and diagnostic API.
* CMSIS DSP V1.5.1 scalar `arm_biquad_cascade_df2T_f32.c`: ARM, Apache-2.0.
  Included unchanged from the existing STM32 tree. Full license is at
  `../stm32-max30102-libdriver/Drivers/CMSIS/LICENSE.txt`. `include/arm_math.h`
  supplies only the scalar C ABI on RISC-V; ARM intrinsics are not selected.
* Existing SafeWear bandpass wrapper, spectral HR tracker, bounded optical
  exposure policy, and candidate-history aggregation use the same portable source as earlier
  wrist trials and their regression tests. No fitted offset or fixed normal
  HR/SpO2 value is introduced by this port.

The original MAX30102 acquisition derives from the node's bounded acquisition
code and rsecss/helmet revision `aefdb2b`, Apache-2.0. Existing node attribution
and licenses remain in `../node/THIRD_PARTY.md` and `../node/third_party`.
Arduino-ESP32 and its existing BLE/Wire dependencies remain pinned by
`platformio.ini`.

OLED display: U8g2 2.36.18 by olikraus (https://github.com/olikraus/u8g2), BSD-2-Clause,
pinned in `platformio.ini`. Linked into `env:wrist` (status display, since 2026-12-06) and the
`env:oled_test*` bring-up test.

Upstream code and software tests do not establish accuracy on the current wrist
hardware. Human reference comparisons and physical acceptance remain separate.
