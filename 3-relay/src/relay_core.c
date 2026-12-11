// ========================================================================
// TỔNG QUAN: logic chuyển tiếp của relay (thuần C)
// - valid_frame: chỉ chuyển khung đúng phiên bản, loại, độ dài, CRC.
// - seen_before: nhớ 32 khung gần nhất trong 60 s để không phát lại khung trùng.
// - Sự kiện: hàng đợi 4 chỗ, ưu tiên. Snapshot: chỉ giữ cái mới nhất của mỗi thiết bị.
// - relay_next: chọn khung để phát, cộng thêm thời gian trễ vào "tuổi" số đo và tính lại CRC.
// ========================================================================
#include "relay_core.h"
#include "node_core.h"   /* sw_crc16: cùng CRC16 CCITT-FALSE với node */
#include <string.h>

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void set16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static uint16_t age_add(uint16_t age, uint32_t delay) {
    return age == 65535U || (uint32_t)age + delay >= 65535U ? 65535U : (uint16_t)(age + delay);
}

void relay_init(relay_state *s, uint32_t now) {
    memset(s, 0, sizeof(*s));
    s->eligible_ms = now + RELAY_BOOT_COOLDOWN_MS;
}

// ► Thời gian phải nghỉ sau khi phát (giới hạn chu kỳ phát của băng 433 MHz).
uint32_t relay_off_time(uint32_t airtime_ms, uint8_t length) {
    uint32_t minimum = length == 20U ? 1401U : 3175U;
    uint32_t off = airtime_ms * 99U;
    return off > minimum ? off : minimum;
}

// ► Kiểm khung: phiên bản 1, loại khung, độ dài 20/70, mã sự kiện 1-4, node khác 0, đúng CRC.
static bool valid_frame(const uint8_t *d, uint8_t length) {
    if (length < 20U || d[0] != 1U) return false;
    if (d[1] == 2U) {
        if (length != 20U || d[16] < 1U || d[16] > 4U) return false;  /* mã 1..4, gồm cả VITAL_ALERT (protocol-v1) */
    } else if (d[1] == 1U || d[1] == 3U) {
        if (length != 70U) return false;
    } else {
        return false;
    }
    if (get16(d + 2) == 0U) return false;
    return sw_crc16(d, (uint16_t)(length - 2U)) == get16(d + length - 2U);
}

static bool same_key(const relay_seen *e, const uint8_t *d) {
    return e->used && e->type == d[1] && e->code == (d[1] == 2U ? d[16] : 0U) &&
           e->node == get16(d + 2) && e->boot == get32(d + 4) && e->sequence == get32(d + 8);
}

/* true nếu đã thấy; nếu chưa thì ghi nhớ (vào ô trống, không có thì ô cũ nhất) */
// ► Đã thấy khung này chưa (khóa = loại, mã, node, boot, seq; nhớ 60 s). remember = true thì ghi nhớ luôn.
static bool seen_before(relay_state *s, const uint8_t *d, uint32_t now, bool remember) {
    relay_seen *slot = NULL;
    for (unsigned i = 0; i < RELAY_SEEN_SLOTS; ++i) {
        relay_seen *e = &s->seen[i];
        if (e->used && now - e->seen_ms >= RELAY_SEEN_TTL_MS) e->used = false;
        if (same_key(e, d)) return true;
        if (!slot || (slot->used && (!e->used || (int32_t)(e->seen_ms - slot->seen_ms) < 0))) slot = e;
    }
    if (remember) {
        *slot = (relay_seen){d[1], d[1] == 2U ? d[16] : 0U, get16(d + 2), get32(d + 4), get32(d + 8), now, true};
    }
    return false;
}

enum relay_verdict relay_receive(relay_state *s, const uint8_t *data, uint8_t length, uint32_t now) {
    if (!valid_frame(data, length)) { ++s->rx_invalid; return RELAY_INVALID; }
    ++s->rx_valid;
    if (data[1] == 2U) {
        /* Hàng đợi đầy: không ghi nhớ sự kiện, để lần phát lại sau của node
         * vẫn được chuyển tiếp khi có chỗ trống. */
        bool full = s->event_count == RELAY_EVENT_SLOTS;
        if (seen_before(s, data, now, !full)) { ++s->duplicates; return RELAY_DUPLICATE; }
        if (full) { ++s->event_drops; return RELAY_EVENT_FULL; }
        memcpy(s->events[s->event_count].bytes, data, 20);
        s->events[s->event_count].sends = 0;
        ++s->event_count;
        return RELAY_QUEUED;
    }
    if (seen_before(s, data, now, true)) { ++s->duplicates; return RELAY_DUPLICATE; }
    /* Chỉ giữ bản mới nhất theo (node, loại): khung mới thay khung đang chờ. */
    relay_telemetry *slot = NULL, *free_slot = NULL, *oldest = NULL;
    for (unsigned i = 0; i < RELAY_TELEMETRY_SLOTS; ++i) {
        relay_telemetry *t = &s->telemetry[i];
        if (!t->used) { if (!free_slot) free_slot = t; continue; }
        if (t->bytes[1] == data[1] && get16(t->bytes + 2) == get16(data + 2)) slot = t;
        if (!oldest || (int32_t)(t->received_ms - oldest->received_ms) < 0) oldest = t;
    }
    if (!slot) slot = free_slot ? free_slot : oldest;
    if (slot->used) ++s->telemetry_drops;
    memcpy(slot->bytes, data, 70);
    slot->received_ms = now;
    slot->used = true;
    return RELAY_QUEUED;
}

// ► Chọn khung phát tiếp: bỏ snapshot cũ hơn 2 s; sự kiện trước; cập nhật tuổi số đo và CRC.
bool relay_next(relay_state *s, uint32_t now, relay_tx *out) {
    out->length = 0;
    for (unsigned i = 0; i < RELAY_TELEMETRY_SLOTS; ++i) {
        relay_telemetry *t = &s->telemetry[i];
        if (t->used && now - t->received_ms > RELAY_TELEMETRY_MAX_WAIT_MS) { t->used = false; ++s->expired; }
    }
    if ((int32_t)(now - s->eligible_ms) < 0) return false;
    if (s->event_count) {
        memcpy(out->bytes, s->events[0].bytes, 20);
        out->length = 20;
        s->event_in_flight = true;
        return true;
    }
    relay_telemetry *pick = NULL;
    for (unsigned i = 0; i < RELAY_TELEMETRY_SLOTS; ++i) {
        relay_telemetry *t = &s->telemetry[i];
        if (t->used && (!pick || (int32_t)(t->received_ms - pick->received_ms) < 0)) pick = t;
    }
    if (!pick) return false;
    uint32_t delay = now - pick->received_ms;
    memcpy(out->bytes, pick->bytes, 70);
    pick->used = false;
    if (out->bytes[1] == 1U) {             /* gói dữ liệu: tuổi HR/SpO2 cộng thêm thời gian trễ ở relay */
        set16(out->bytes + 24, age_add(get16(out->bytes + 24), delay));
        set16(out->bytes + 26, age_add(get16(out->bytes + 26), delay));
    } else {                               /* gói PPG: age_ms lúc phát, tối đa 2000 */
        uint32_t age = (uint32_t)get16(out->bytes + 50) + delay;
        if (age > 2000U) { ++s->expired; return false; }
        set16(out->bytes + 50, (uint16_t)age);
    }
    set16(out->bytes + 68, sw_crc16(out->bytes, 68));
    out->length = 70;
    s->event_in_flight = false;
    return true;
}

// ► Ghi nhận đã phát: tính giờ nghỉ; mỗi sự kiện phát 2 lần rồi mới bỏ khỏi hàng đợi.
void relay_sent(relay_state *s, uint32_t now, uint32_t airtime_ms, uint8_t length) {
    s->eligible_ms = now + relay_off_time(airtime_ms, length);
    ++s->forwarded;
    if (s->event_in_flight && s->event_count && ++s->events[0].sends >= RELAY_EVENT_SENDS) {
        for (unsigned i = 1; i < s->event_count; ++i) s->events[i - 1] = s->events[i];
        --s->event_count;
    }
    s->event_in_flight = false;
}
