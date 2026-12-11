#include "ppg_bandpass.h"
#include "arm_math.h"
#include <math.h>
/* Coefficients: scipy 1.18.1 butter(2,[0.9,3],fs=25,btype='bandpass',output='sos');
 * initial = sosfilt_zi of the same design. Low edge raised from 0.7 Hz after
 * wrist raw windows (29 Oct) showed 0.25-0.38 Hz shared variation defeating
 * the IR ACF gate; cost is ~-5 dB at 48 bpm and ~-8.7 dB at 40 bpm.
 * CMSIS DF2T feedback signs are the opposite of SciPy. CMSIS implementation
 * remains the bundled Apache-2.0 V1.5.1 source. Odd-reflection pad and two
 * passes avoid phase mismatch and reduce finite-window startup artifacts. */
static float coeffs[10]={.050171462071f,.100342924142f,.050171462071f,
 1.243207760039f,-.587433357915f,1,-2,1,1.749104034858f,-.808263197145f};
static const float initial[4]={.532835291412f,-.292306152815f,-.583006753483f,.583006753483f};
static float work[230];
int sw_ppg_bandpass(float *samples,unsigned count){
 unsigned i,pass;float state[4],t;
 arm_biquad_cascade_df2T_instance_f32 filter={2,state,coeffs};
 if(!samples || count!=200)return 0;
 for(i=0;i<count;i++){if(!isfinite(samples[i]))return 0;work[i+15]=samples[i];}
 for(i=0;i<15;i++){
  work[i]=2*samples[0]-samples[15-i];
  work[215+i]=2*samples[199]-samples[198-i];
 }
 for(pass=0;pass<2;pass++){
  for(i=0;i<4;i++)state[i]=initial[i]*work[0];
  arm_biquad_cascade_df2T_f32(&filter,work,work,230);
  for(i=0;i<115;i++){t=work[i];work[i]=work[229-i];work[229-i]=t;}
 }
 for(i=0;i<count;i++){if(!isfinite(work[i+15]))return 0;samples[i]=work[i+15];}
 return 1;
}
