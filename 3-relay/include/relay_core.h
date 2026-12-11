// ========================================================================
// TỔNG QUAN: khai báo trạng thái và hàm của relay_core.c
// relay_state chứa: bảng khung đã thấy, hàng đợi sự kiện, snapshot mới nhất, thời điểm được phát.
// ========================================================================
#ifndef SAFEWEAR_RELAY_CORE_H
#define SAFEWEAR_RELAY_CORE_H
#include <stdbool.h>
#include <stdint.h>

#define RELAY_SEEN_SLOTS 32U
#define RELAY_SEEN_TTL_MS 60000U
#define RELAY_EVENT_SLOTS 4U
#define RELAY_EVENT_SENDS 2U       /* số lần phát mỗi sự kiện được chuyển tiếp */
#define RELAY_TELEMETRY_SLOTS 4U
#define RELAY_TELEMETRY_MAX_WAIT_MS 2000U
#define RELAY_BOOT_COOLDOWN_MS 3200U

enum relay_verdict {
    RELAY_QUEUED = 0,
    RELAY_DUPLICATE,      /* đã thấy gần đây (từ node hoặc relay khác) */
    RELAY_INVALID,        /* sai độ dài/phiên bản/loại/CRC */
    RELAY_EVENT_FULL,     /* hàng đợi sự kiện đầy: bỏ và đếm */
};

typedef struct {
    uint8_t type, code;
    uint16_t node;
    uint32_t boot, sequence, seen_ms;
    bool used;
} relay_seen;

typedef struct {
    uint8_t bytes[20];
    uint8_t sends;
} relay_event;

typedef struct {
    uint8_t bytes[70];
    uint32_t received_ms;
    bool used;
} relay_telemetry;

typedef struct {
    relay_seen seen[RELAY_SEEN_SLOTS];
    relay_event events[RELAY_EVENT_SLOTS];
    uint8_t event_count;
    relay_telemetry telemetry[RELAY_TELEMETRY_SLOTS];
    uint32_t eligible_ms;          /* thời điểm sớm nhất được phát tiếp (thời gian nghỉ) */
    bool event_in_flight;          /* lần relay_next gần nhất đã trả events[0] */
    uint32_t rx_valid, rx_invalid, duplicates, forwarded, event_drops, telemetry_drops, expired;
} relay_state;

/* Khung cần phát tiếp; `length` = 0 nghĩa là không có gì. */
typedef struct {
    uint8_t bytes[70];
    uint8_t length;
} relay_tx;

void relay_init(relay_state *s, uint32_t now);
/* Kiểm tra khung nhận được và xếp vào hàng để chuyển tiếp. */
enum relay_verdict relay_receive(relay_state *s, const uint8_t *data, uint8_t length, uint32_t now);
/* Chọn khung kế tiếp nếu đã hết thời gian nghỉ. Sự kiện trước, sau đó đến
 * gói dữ liệu chờ lâu nhất; gói chờ quá 2 s thì bỏ. */
bool relay_next(relay_state *s, uint32_t now, relay_tx *out);
/* Báo kết thúc một lần phát bắt đầu từ relay_next (có đo thời gian phát). */
void relay_sent(relay_state *s, uint32_t now, uint32_t airtime_ms, uint8_t length);
/* Thời gian nghỉ sau một lần phát: >= 99 lần thời gian phát, không dưới mức tối thiểu của giao thức. */
uint32_t relay_off_time(uint32_t airtime_ms, uint8_t length);
#endif
