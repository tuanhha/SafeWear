// ========================================================================
// TỔNG QUAN: tính HR và SpO2 từ cửa sổ mẫu quang
// Giữ cửa sổ trượt 200 mẫu (8 s ở 25 Hz) của hai kênh đỏ và IR.
// Khoảng mỗi 1 s (sw_bench_spo2_poll) tính một kết quả rồi cho qua nhiều "cổng" chất lượng.
// Kết quả kèm "reason" (mã lý do trong spo2_measurement.h), ví dụ MOTION, CONTACT, VALID.
//
// Nguyên lý SpO2: máu giàu oxy hấp thụ ánh sáng đỏ và hồng ngoại khác nhau.
// Tỷ số R = (AC_đỏ/DC_đỏ)/(AC_IR/DC_IR) -> SpO2 theo đường cong hiệu chuẩn
// (trong algorithm_by_RF.c). AC = phần dao động theo mạch đập, DC = mức nền.
// ========================================================================
#include "spo2_measurement.h"
#include "algorithm_by_RF.h"
#include "hr_tracker.h"
#include <math.h>
#include <string.h>

static uint32_t red[SW_BENCH_SPO2_SAMPLES], infrared[SW_BENCH_SPO2_SAMPLES];
static uint32_t new_samples, last_sample_ms;
static int have_sample;
static sw_bench_spo2_result result;
static uint32_t history[5], history_ms[5], history_count;
static uint32_t pending[5], pending_ms[5], pending_count;
static uint32_t ac_ring[SW_BENCH_SPO2_SURGE_WINDOWS], ac_count;
static uint32_t anchor_centi, anchor_ms, anchor_valid;
static void set_anchor(uint32_t value,uint32_t now){anchor_centi=value;anchor_ms=now;anchor_valid=1;}
/* Giá trị thấp phải đi tới được từ ứng viên được chấp nhận gần nhất bằng một đợt giảm hợp lý. */
// ► SpO2 thật không tụt nhanh hơn ~1 %/s. Giá trị dưới 90 % chỉ được nhận nếu đi từ mốc
//   trước đó xuống với tốc độ hợp lý; tụt đột ngột thường là nhiễu.
static int descent_ok(uint32_t value,uint32_t now){
 uint32_t allowed,drop;
 if(value>=SW_BENCH_SPO2_LOW_CENTI)return 1;
 if(!anchor_valid || now-anchor_ms>SW_BENCH_SPO2_ANCHOR_MS)return 0;
 allowed=(now-anchor_ms)/1000U*SW_BENCH_SPO2_DROP_RATE_CENTI_S;
 if(allowed<SW_BENCH_SPO2_DROP_STEP_CENTI)allowed=SW_BENCH_SPO2_DROP_STEP_CENTI;
 drop=anchor_centi>value?anchor_centi-value:0;
 return drop<=allowed;
}
static void clear_current(void) {
 result.percent=result.centi_percent=result.ratio_ppm=SW_BENCH_SPO2_UNKNOWN;
 result.raw_centi=result.hr_bpm=SW_BENCH_SPO2_UNKNOWN;
 result.valid=0;result.hr_valid=0;result.median_count=0;result.mad_centi=0;
}
static void clear_output(void) {clear_current();history_count=0;pending_count=0;}
// ► Bỏ các giá trị cũ hơn 6 s khỏi lịch sử.
static uint32_t prune(uint32_t *values,uint32_t *stamps,uint32_t count,uint32_t now){
 uint32_t i,kept=0;
 for(i=0;i<count;i++)if(now-stamps[i]<=6000U){
  values[kept]=values[i];stamps[kept++]=stamps[i];
 }
 return kept;
}
static void prune_history(uint32_t now){
 history_count=prune(history,history_ms,history_count,now);
 pending_count=prune(pending,pending_ms,pending_count,now);
}
static void append(uint32_t *values,uint32_t *stamps,uint32_t *count,uint32_t value,uint32_t now){
 if(*count<5){values[*count]=value;stamps[(*count)++]=now;return;}
 memmove(values,values+1,4*sizeof(values[0]));memmove(stamps,stamps+1,4*sizeof(stamps[0]));
 values[4]=value;stamps[4]=now;
}
static uint32_t distance(uint32_t a,uint32_t b){return a>b?a-b:b-a;}
// ► Trung vị: sắp xếp rồi lấy phần tử giữa; ít bị ảnh hưởng bởi một giá trị sai.
static uint32_t median(uint32_t *values,uint32_t count) {
 uint32_t sorted[5],i,j,t;
 for(i=0;i<count;i++)sorted[i]=values[i];
 for(i=1;i<count;i++)for(j=i;j && sorted[j]<sorted[j-1];j--){t=sorted[j];sorted[j]=sorted[j-1];sorted[j-1]=t;}
 return count&1U?sorted[count/2]:(sorted[count/2-1]+sorted[count/2])/2U;
}

// ► Xóa cửa sổ và kết quả, ghi lại lý do (gọi khi mất mẫu, đổi LED, lỗi cảm biến).
void sw_bench_spo2_invalidate(uint32_t reason) {
 clear_output();rf_reset();sw_hr_tracker_reset();ac_count=0;
 /* Lỗi thu ngắn vẫn giữ mốc giảm; tiếp xúc mới thì không. */
 if(reason==SW_BENCH_SPO2_CONTACT || reason==SW_BENCH_SPO2_CLIPPED || reason==SW_BENCH_SPO2_WARMUP)anchor_valid=0;
 result.correlation_ppm=1000000U;result.periodicity_ppm=0;
 result.reason = reason;
 result.window_samples = 0;
 new_samples = 0;
 have_sample = 0;
}

void sw_bench_spo2_init(void) {
 memset(&result, 0, sizeof(result));
 sw_bench_spo2_invalidate(SW_BENCH_SPO2_WARMUP);
}

// ► Nhận một mẫu: lấy 18 bit; IR < 1000 -> không chạm da (CONTACT); >= 250000 -> bão hòa
//   (CLIPPED); cách mẫu trước > 160 ms -> mẫu bị đứt (STALE). Mẫu tốt thì đẩy vào cửa sổ 200 mẫu.
void sw_bench_spo2_push(uint32_t r, uint32_t ir, uint32_t now) {
 /* SparkFun MAX3010x 72d5308: các kênh FIFO mang giá trị ADC 18 bit.
  * Giữ từ và bộ đếm gốc trong chẩn đoán chính để điều tra. */
 r &= 0x3ffffUL;
 ir &= 0x3ffffUL;
 if (r < 1000U || ir < 1000U) {
  sw_bench_spo2_invalidate(SW_BENCH_SPO2_CONTACT);
  return;
 }
 if (r >= 250000U || ir >= 250000U) {
  sw_bench_spo2_invalidate(SW_BENCH_SPO2_CLIPPED);
  return;
 }
 if (have_sample && now - last_sample_ms > 160U)
  sw_bench_spo2_invalidate(SW_BENCH_SPO2_STALE);
 if (result.window_samples < SW_BENCH_SPO2_SAMPLES) {
  uint32_t i = result.window_samples++;
  red[i] = r;
  infrared[i] = ir;
 } else {
  memmove(red, red + 1, (SW_BENCH_SPO2_SAMPLES-1U) * sizeof(red[0]));
  memmove(infrared, infrared + 1, (SW_BENCH_SPO2_SAMPLES-1U) * sizeof(infrared[0]));
  red[SW_BENCH_SPO2_SAMPLES-1U] = r;
  infrared[SW_BENCH_SPO2_SAMPLES-1U] = ir;
 }
 ++new_samples;
 last_sample_ms = now;
 have_sample = 1;
}

/* Việc đánh giá chất lượng theo tương quan đã khử xu hướng và tính tuần hoàn của RF.
 * Tiếp xúc/bão hòa và năng lượng cửa sổ vẫn được kiểm tra riêng. */
// ► Kiểm nhanh chất lượng quang: tỷ lệ AC/DC của cả hai kênh phải <= 0,2 (lớn hơn là do cử động).
static int optical_quality(void) {
 double sr = 0, si = 0, rr = 0, ii = 0;
 uint32_t i;
 for (i = 0; i < SW_BENCH_SPO2_SAMPLES; ++i) {
  sr += red[i];
  si += infrared[i];
 }
 {
  double mr = sr / SW_BENCH_SPO2_SAMPLES;
  double mi = si / SW_BENCH_SPO2_SAMPLES;
  double ar, ai;
  for (i = 0; i < SW_BENCH_SPO2_SAMPLES; ++i) {
   double r = red[i] - mr, ir = infrared[i] - mi;
   rr += r * r;
   ii += ir * ir;
  }
  if (rr <= 0 || ii <= 0) return 0;
  ar = sqrt(rr / SW_BENCH_SPO2_SAMPLES) / mr;
  ai = sqrt(ii / SW_BENCH_SPO2_SAMPLES) / mi;
  return ar <= 0.2 && ai <= 0.2;
 }
}

// ► Tính một kết quả khi cửa sổ đủ 200 mẫu, có >= 25 mẫu mới và đã qua 1 s:
//   1. optical_quality(): AC/DC quá lớn -> nhiễu.
//   2. rf_heart_rate_and_oxygen_saturation(): tự tương quan ra HR, tỷ số R ra SpO2.
//   3. sw_hr_tracker_update(): bám HR bằng phổ tần, ổn định hơn khi tín hiệu kém.
//   4. AC của IR tăng vọt > 2 lần mức thấp gần đây -> MOTION.
//   5. Tương quan đỏ/IR >= 0,90 và R trong 0,02..1,84, nếu không -> WEAK / CORRELATION / ...
//   6. descent_ok(): loại giá trị tụt quá nhanh.
//   7. Giá trị lệch > 3 % so với trung vị phải lặp lại 4 lần mới được nhận.
//   8. Trung vị của 5 giá trị gần nhất (cần >= 4) -> kết quả VALID.
void sw_bench_spo2_poll(uint32_t now) {
 int32_t computed_hr = -999;
 float computed_spo2=-999,periodicity=0,correlation=0,r,stats[4];
 uint32_t value,chosen,deviations[5],i,hr,surge=0;
 int descent;
 int8_t sv = 0, hv = 0;
 if (have_sample && now - last_sample_ms > 160U) {
  sw_bench_spo2_invalidate(SW_BENCH_SPO2_STALE);
  return;
 }
 if (result.window_samples < SW_BENCH_SPO2_SAMPLES || new_samples < 25U)
  return;
 if (result.calculations && now - result.last_calculation_ms < 1000U)
  return;
 result.percent = SW_BENCH_SPO2_UNKNOWN;
 result.valid = 0;result.hr_valid=0;result.hr_bpm=UINT32_MAX;
 new_samples = 0;
 result.last_calculation_ms = now;
 ++result.calculations;
 prune_history(now);
 if (!optical_quality()) {
  clear_output();rf_reset();ac_count=0;
  result.reason = SW_BENCH_SPO2_QUALITY;
  ++result.quality_rejections;
  return;
 }
 rf_heart_rate_and_oxygen_saturation(infrared, SW_BENCH_SPO2_SAMPLES,
     red, &computed_spo2, &sv, &computed_hr, &hv,&periodicity,&correlation);
 /* HR lấy từ bộ bám phổ khi RF có cửa sổ đã lọc; bộ bám được khởi tạo
  * và đồng bộ lại bằng HR tự tương quan của RF. Cổng SpO2 không đổi. */
 {const float *filtered=rf_filtered_ir();uint32_t acf=hv?(uint32_t)computed_hr:0U;
  hr=filtered?sw_hr_tracker_update(filtered,acf,now):acf;}
 rf_signal_stats(stats);
 result.red_dc=(uint32_t)(stats[0]+0.5f);result.ir_dc=(uint32_t)(stats[1]+0.5f);
 result.red_ac_x100=(uint32_t)(stats[2]*100.0f+0.5f);result.ir_ac_x100=(uint32_t)(stats[3]*100.0f+0.5f);
 result.red_cv_ppm=stats[0]>0?(uint32_t)(stats[2]/stats[0]*1000000.0f):0;
 result.ir_cv_ppm=stats[1]>0?(uint32_t)(stats[3]/stats[1]*1000000.0f):0;
 /* So với AC IR nhỏ nhất gần đây; mọi lần tính đều vào vòng đệm,
  * nên một mức mới kéo dài sẽ được chấp nhận sau WINDOWS lần tính. */
 if(result.ir_ac_x100){
  uint32_t low=UINT32_MAX;
  for(i=0;i<ac_count;i++)if(ac_ring[i]<low)low=ac_ring[i];
  surge=ac_count>=SW_BENCH_SPO2_SURGE_MIN && (float)result.ir_ac_x100>SW_BENCH_SPO2_SURGE_FACTOR*(float)low;
  if(ac_count<SW_BENCH_SPO2_SURGE_WINDOWS)ac_ring[ac_count++]=result.ir_ac_x100;
  else{memmove(ac_ring,ac_ring+1,(SW_BENCH_SPO2_SURGE_WINDOWS-1U)*sizeof(ac_ring[0]));ac_ring[SW_BENCH_SPO2_SURGE_WINDOWS-1U]=result.ir_ac_x100;}
 }
 result.correlation_ppm=(uint32_t)((fmaxf(-1.0f,fminf(1.0f,correlation))+1.0f)*1000000.0f);
 result.periodicity_ppm=(uint32_t)(fmaxf(0,fminf(2.0f,periodicity))*1000000.0f);
 r=rf_last_ratio();
 if (!hv || !sv || correlation<SW_BENCH_SPO2_MIN_CORRELATION || !isfinite(computed_spo2) || computed_spo2 < 0 || computed_spo2 > 100 || !isfinite(r) || r<=0.02f || r>=1.84f) {
  /* Ứng viên hiện tại bị từ chối thì không bao giờ công bố giá trị đang giữ. Chỉ giữ
   * các ứng viên được chấp nhận gần đây để khôi phục; lỗi thu thì xóa hết. */
  clear_current();
  if(hr){result.hr_bpm=hr;result.hr_valid=1;result.hr_result_ms=now;}
  if(stats[2]<4 || stats[3]<4){result.reason=SW_BENCH_SPO2_WEAK;result.weak_rejections++;}
  else if(correlation<0.8f)result.reason=SW_BENCH_SPO2_CORRELATION;
  else if(!hv)result.reason=SW_BENCH_SPO2_APERIODIC;
  else result.reason=correlation<SW_BENCH_SPO2_MIN_CORRELATION?SW_BENCH_SPO2_CORRELATION:SW_BENCH_SPO2_ALGORITHM;
  return;
 }
 value=(uint32_t)(computed_spo2*100.0f+0.5f);
 result.raw_centi=value;
 if(hr){result.hr_bpm=hr;result.hr_valid=1;result.hr_result_ms=now;}
 result.ratio_ppm=(uint32_t)(r*1000000.0f+0.5f);
 descent=descent_ok(value,now);
 if(surge || !descent){
  /* Chuyển động hoặc bước giảm thấp vô lý không được hiện, cũng không được góp vào việc
   * đặt lại mốc. R >= 1 chỉ được chấp nhận trong một đợt giảm đã xác nhận. */
  pending_count=0;result.centi_percent=SW_BENCH_SPO2_UNKNOWN;
  result.median_count=history_count;result.mad_centi=0;
  result.reason=surge?SW_BENCH_SPO2_MOTION:r>=SW_BENCH_SPO2_MAX_RATIO?SW_BENCH_SPO2_RATIO_HIGH:SW_BENCH_SPO2_LOW_UNCONFIRMED;
  /* Khoảng thời gian cho phép chỉ bù cho các đoạn không có ứng viên dùng được (ví dụ chuyển động),
   * không bù cho thời gian ngồi xem một mức thấp vô lý: một mức thấp giả kéo dài
   * (có lần kéo dài 43 s) không được trở thành "hợp lý" chỉ vì chờ đủ lâu. */
  if(!surge && anchor_valid)anchor_ms=now;
  return;
 }
 if(history_count>=3?distance(value,median(history,history_count))>SW_BENCH_SPO2_JUMP_CENTI:pending_count>0){
  /* Giữ lại một bước nhảy đến khi đủ ứng viên khớp nhau xác nhận.
   * Trong lúc đó màn hình để trống; không lặp lại trung vị cũ. Khi lịch sử cũ đã hết hạn,
   * ứng viên chưa xác nhận vẫn cần đồng thuận. */
  if(pending_count && distance(value,median(pending,pending_count))>SW_BENCH_SPO2_JUMP_CENTI)pending_count=0;
  append(pending,pending_ms,&pending_count,value,now);
  if(pending_count<SW_BENCH_SPO2_REANCHOR_COUNT){
   result.centi_percent=SW_BENCH_SPO2_UNKNOWN;result.median_count=history_count;result.mad_centi=0;
   result.reason=SW_BENCH_SPO2_JUMP;
   return;
  }
  memcpy(history,pending,sizeof(history));memcpy(history_ms,pending_ms,sizeof(history_ms));
  history_count=pending_count;pending_count=0;
 } else {
  pending_count=0;
  append(history,history_ms,&history_count,value,now);
 }
 set_anchor(value,now);
 result.median_count=history_count;
 if(history_count<4){result.reason=SW_BENCH_SPO2_WARMUP;return;}
 chosen=median(history,history_count);
 for(i=0;i<history_count;i++)deviations[i]=history[i]>chosen?history[i]-chosen:chosen-history[i];
 result.mad_centi=median(deviations,history_count);
 result.percent=(chosen+50U)/100U;result.centi_percent=chosen;
 result.valid = 1;
 result.reason = SW_BENCH_SPO2_VALID;
 result.result_ms = now;
}

const sw_bench_spo2_result *sw_bench_spo2_get(void) { return &result; }
