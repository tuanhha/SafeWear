#ifndef SW_PPG_BANDPASS_H
#define SW_PPG_BANDPASS_H
/* Experimental 0.7–3 Hz Butterworth, 25 Hz input, fixed 200-sample window.
 * Same filter on both channels; no oxygen calibration. Non-reentrant. */
int sw_ppg_bandpass(float *samples, unsigned count);
#endif
