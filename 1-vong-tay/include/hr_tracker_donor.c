// ========================================================================
// TỔNG QUAN: bám nhịp tim bằng phổ tần số
// Ý tưởng: nhịp tim là tần số trội trong tín hiệu đã lọc.
//   1. Giảm mẫu còn 12,5 Hz, nhân cửa sổ Hann.
//   2. Goertzel: tính năng lượng tại từng nhịp 40..180 bpm (bước 1 bpm).
//   3. Lần đầu: chỉ nhận khi đỉnh phổ khớp HR của tự tương quan trong 6 bpm.
//   4. Các lần sau: đi theo đỉnh gần nhất trong ±12 bpm; 10 s không bám được thì bỏ.
// ========================================================================
#include "hr_tracker.h"
#include <math.h>

#define DECIMATED 100U
#define BINS (SW_HR_TRACK_MAX_BPM-SW_HR_TRACK_MIN_BPM+1U)
/* Bộ đệm tĩnh để không chiếm ~1 KB ngăn xếp; chỉ dùng một thể hiện. */
static float hann[DECIMATED], power[BINS], d[DECIMATED];
static int hann_ready;
static uint32_t track_bpm, last_ms;

static uint32_t distance(uint32_t a,uint32_t b){return a>b?a-b:b-a;}

void sw_hr_tracker_reset(void){track_bpm=0;}

static void spectrum(const float *filtered){
 uint32_t b,i;
 if(!hann_ready){
  for(i=0;i<DECIMATED;i++)hann[i]=0.5f-0.5f*cosf(6.2831853f*(float)i/(float)(DECIMATED-1U));
  hann_ready=1;
 }
 for(i=0;i<DECIMATED;i++)d[i]=filtered[2U*i]*hann[i];
 for(b=0;b<BINS;b++){
  float c=2.0f*cosf(6.2831853f*(float)(SW_HR_TRACK_MIN_BPM+b)/750.0f),s1=0,s2=0,s;
  for(i=0;i<DECIMATED;i++){s=d[i]+c*s1-s2;s2=s1;s1=s;}
  power[b]=s1*s1+s2*s2-c*s1*s2;
 }
}

uint32_t sw_hr_tracker_update(const float *filtered, uint32_t acf_bpm, uint32_t now){
 uint32_t b,top=0,out=0,best=0;float max=0,top_power=0,best_power=0;
 if(!filtered)return 0;
 spectrum(filtered);
 for(b=0;b<BINS;b++)if(power[b]>max)max=power[b];
 if(!(max>0))return 0;
 /* Đỉnh cục bộ mạnh nhất; hai đầu mút không phải đỉnh nhưng vẫn dùng để lấy thang đo. */
 for(b=1;b+1<BINS;b++)if(power[b]>=power[b-1] && power[b]>=power[b+1] && power[b]>top_power){
  top_power=power[b];top=SW_HR_TRACK_MIN_BPM+b;
 }
 if(!top)return 0;
 if(track_bpm && now-last_ms>SW_HR_TRACK_TIMEOUT_MS)track_bpm=0;
 if(!track_bpm){
  if(acf_bpm && distance(acf_bpm,top)<=SW_HR_TRACK_AGREE_BPM)out=top;
 } else if(acf_bpm && distance(acf_bpm,top)<=SW_HR_TRACK_AGREE_BPM && distance(top,track_bpm)<=SW_HR_TRACK_RESYNC_BPM){
  out=top;
 } else {
  for(b=1;b+1<BINS;b++){
   uint32_t bpm=SW_HR_TRACK_MIN_BPM+b;
   if(distance(bpm,track_bpm)>SW_HR_TRACK_SEARCH_BPM || power[b]<SW_HR_TRACK_MIN_RELATIVE*max)continue;
   if(power[b]>=power[b-1] && power[b]>=power[b+1] && power[b]>best_power){best_power=power[b];best=bpm;}
  }
  out=best;
 }
 if(out){track_bpm=out;last_ms=now;}
 return out;
}
