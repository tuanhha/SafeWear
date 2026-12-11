// ========================================================================
// TỔNG QUAN: ngưỡng và mã lý do của phép đo SpO2/HR
// Các hằng ngưỡng dùng trong spo2_measurement.c và bảng mã lý do (reason):
// vì sao một lần tính được nhận (VALID) hoặc bị loại (MOTION, CONTACT, CLIPPED, ...).
// ========================================================================
#ifndef SAFEWEAR_SPO2_MEASUREMENT_H
#define SAFEWEAR_SPO2_MEASUREMENT_H

#include <stdint.h>

#define SW_BENCH_SPO2_UNKNOWN UINT32_MAX
#define SW_BENCH_SPO2_SAMPLES 200U
/* Thử trên cổ tay 29/10: một đợt AC chỉ tăng ở kênh đỏ vẫn qua cổng 0,8 của RF (tương quan 0,81-0,87)
 * và cho 72 % trong khi máy LK87 đo 98 %. Đoạn tín hiệu tốt có tương quan 0,93-0,96. */
#define SW_BENCH_SPO2_MIN_CORRELATION 0.90f
/* Ứng viên lệch xa trung vị đang chạy hơn ngưỡng này phải chờ xác nhận;
 * đủ REANCHOR_COUNT ứng viên khớp nhau thì thay trung vị, nên một thay đổi thật kéo dài
 * sẽ hiện ra sau vài giây thay vì bị chặn mãi. */
#define SW_BENCH_SPO2_JUMP_CENTI 300U
#define SW_BENCH_SPO2_REANCHOR_COUNT 4U
/* Vòng tay C3 27/11: AC của IR tăng ~3 lần trong 5 s; các ứng viên do chuyển động
 * tương quan cao (0,96) và khớp nhau, nên 57-59 % lọt qua cả hai cổng trên.
 * Vì vậy giữ lại SpO2 khi AC của IR lớn hơn FACTOR lần giá trị nhỏ nhất trong WINDOWS
 * lần tính gần nhất. Trên 93 bản ghi cũ, quy tắc này giữ lại 5,4 % giá trị đã hiện. */
#define SW_BENCH_SPO2_SURGE_WINDOWS 10U
#define SW_BENCH_SPO2_SURGE_MIN 3U
#define SW_BENCH_SPO2_SURGE_FACTOR 2.0f
/* AC đỏ xấp xỉ AC IR (R gần 1) là dấu hiệu của chuyển động: mọi giá trị C3 được chấp nhận
 * với R >= 1 ngày 27/11 (57-59 %, 74-75 %) đều sau khi cử động hoặc mới khởi động,
 * R bình thường là 0,22-0,80, và cả 80 giá trị STM32 <= 80 % đều sai so với LK87 98-99 %.
 * Đánh đổi đã được chấp nhận: SpO2 thật dưới khoảng 80 % (R >= 1,0) sẽ bị giữ lại, không hiện. */
#define SW_BENCH_SPO2_MAX_RATIO 1.0f
/* Giảm oxy thật đi qua các giá trị trung gian; mọi giá trị thấp giả gặp đến nay đều là một bước nhảy
 * (97 -> 58, 97 -> 80) hoặc không có giá trị trước (74 % lúc khởi động). Dưới LOW_CENTI, ứng viên
 * phải đi tới được từ ứng viên được chấp nhận gần nhất (giữ trong ANCHOR_MS) với mức giảm tối đa
 * max(DROP_STEP, DROP_RATE mỗi giây trôi qua). Trên 93 bản ghi STM32, quy tắc này chặn 80/80 giá trị
 * <= 80 % (LK87 98-99 %); bước 5 điểm thì lọt 6. Một đợt giảm qua được quy tắc này có thể xuống dưới
 * 80 % kể cả khi R >= 1, nên giảm thật từ từ vẫn hiện ra thay vì bị xóa.
 * Giới hạn: giảm thật đột ngột, hoặc không có mốc (ví dụ thấp ngay khi bật máy), vẫn bị giữ lại
 * với lý do LOW_UNCONFIRMED. */
#define SW_BENCH_SPO2_LOW_CENTI 9000U
#define SW_BENCH_SPO2_DROP_STEP_CENTI 400U
#define SW_BENCH_SPO2_DROP_RATE_CENTI_S 100U
#define SW_BENCH_SPO2_ANCHOR_MS 60000U

enum {
 SW_BENCH_SPO2_WARMUP = 1,
 SW_BENCH_SPO2_CONTACT = 2,
 SW_BENCH_SPO2_CLIPPED = 3,
 SW_BENCH_SPO2_UPPER_BITS = 4,
 SW_BENCH_SPO2_QUALITY = 5,
 SW_BENCH_SPO2_ALGORITHM = 6,
 SW_BENCH_SPO2_STALE = 7,
 SW_BENCH_SPO2_BUS = 8,
 SW_BENCH_SPO2_OVERFLOW = 9,
 SW_BENCH_SPO2_VALID = 10,
 SW_BENCH_SPO2_APERIODIC = 11,
 SW_BENCH_SPO2_WEAK = 12,
 SW_BENCH_SPO2_CORRELATION = 13,
 SW_BENCH_SPO2_JUMP = 14,
 SW_BENCH_SPO2_MOTION = 15,
 SW_BENCH_SPO2_RATIO_HIGH = 16,
 SW_BENCH_SPO2_LOW_UNCONFIRMED = 17
};

typedef struct {
 uint32_t percent, valid, reason, window_samples;
 uint32_t calculations, quality_rejections, last_calculation_ms, result_ms;
 uint32_t centi_percent, ratio_ppm;
 uint32_t correlation_ppm, periodicity_ppm, hr_bpm, raw_centi, median_count, mad_centi;
 uint32_t red_dc,ir_dc,red_ac_x100,ir_ac_x100,red_cv_ppm,ir_cv_ppm,weak_rejections;
 uint32_t hr_valid,hr_result_ms;
} sw_bench_spo2_result;

/* Chỉ một thể hiện: thuật toán Maxim dùng lại cũng có mảng đệm tĩnh.
 * Đầu vào là từ 18 bit thô, 25 cặp mẫu/giây. Không có cổng IMU. */
void sw_bench_spo2_init(void);
void sw_bench_spo2_invalidate(uint32_t reason);
void sw_bench_spo2_push(uint32_t red, uint32_t ir, uint32_t now);
void sw_bench_spo2_poll(uint32_t now);
const sw_bench_spo2_result *sw_bench_spo2_get(void);

#endif
