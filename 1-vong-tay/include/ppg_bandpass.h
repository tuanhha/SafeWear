#ifndef SW_PPG_BANDPASS_H
#define SW_PPG_BANDPASS_H
/* Bộ lọc Butterworth thông dải (thử nghiệm), đầu vào 25 Hz, cửa sổ cố định 200 mẫu.
 * Cùng một bộ lọc cho cả hai kênh; không hiệu chuẩn oxy. Không tái nhập được. */
int sw_ppg_bandpass(float *samples, unsigned count);
#endif
