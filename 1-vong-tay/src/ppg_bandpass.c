// ========================================================================
// TỔNG QUAN: bộ lọc thông dải 0,9-3 Hz cho tín hiệu PPG
// Giữ lại dao động 54-180 nhịp/phút (dải nhịp tim), bỏ trôi nền chậm và nhiễu nhanh.
// Butterworth bậc 2, hệ số tính sẵn (coeffs). Lọc xuôi rồi lọc ngược để không lệch pha,
// đỉnh mạch giữ đúng vị trí. Hai đầu mảng được "phản xạ" 15 mẫu để giảm méo ở biên.
// ========================================================================
#include "ppg_bandpass.h"
#include "arm_math.h"
#include <math.h>
/* Hệ số: scipy 1.18.1 butter(2,[0.9,3],fs=25,btype='bandpass',output='sos');
 * giá trị đầu = sosfilt_zi của cùng thiết kế. Cạnh dưới nâng từ 0,7 Hz sau khi các cửa sổ thô
 * trên cổ tay (29/10) có dao động chung 0,25-0,38 Hz làm hỏng cổng tự tương quan IR;
 * cái giá là ~-5 dB ở 48 bpm và ~-8,7 dB ở 40 bpm.
 * Dấu hồi tiếp DF2T của CMSIS ngược với SciPy. Phần cài đặt vẫn là mã CMSIS V1.5.1
 * (Apache-2.0) đi kèm. Đệm phản xạ lẻ và lọc hai chiều tránh lệch pha và giảm nhiễu đầu cửa sổ. */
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
