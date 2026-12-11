/* SafeWear LoRa relay: portable store-and-forward logic (no HAL, host-testable).
 *
 * Frames are protocol v1 (docs/protocol-v1.md). The relay keeps the header and
 * event bytes unchanged; snapshots/PPG only get their age fields increased by
 * the relay queue delay (like the node scheduler) and a recomputed CRC.
 * Duplicate suppression key: events (node, boot, sequence, event_code);
 * telemetry (type, node, boot, sequence). Ages are excluded from the key so a
 * copy forwarded by another relay is recognised and not forwarded again. */
#ifndef SAFEWEAR_RELAY_CORE_H
#define SAFEWEAR_RELAY_CORE_H
#include <stdbool.h>
#include <stdint.h>

#define RELAY_SEEN_SLOTS 32U
#define RELAY_SEEN_TTL_MS 60000U
#define RELAY_EVENT_SLOTS 4U
#define RELAY_EVENT_SENDS 2U       /* transmissions per relayed event */
#define RELAY_TELEMETRY_SLOTS 4U
#define RELAY_TELEMETRY_MAX_WAIT_MS 2000U
#define RELAY_BOOT_COOLDOWN_MS 3200U

enum relay_verdict {
    RELAY_QUEUED = 0,
    RELAY_DUPLICATE,      /* already seen recently (from the node or another relay) */
    RELAY_INVALID,        /* wrong length/version/type/CRC */
    RELAY_EVENT_FULL,     /* event queue full: dropped, counted */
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
    uint32_t eligible_ms;          /* earliest next transmission (off-time) */
    bool event_in_flight;          /* last relay_next returned events[0] */
    uint32_t rx_valid, rx_invalid, duplicates, forwarded, event_drops, telemetry_drops, expired;
} relay_state;

/* What to transmit next; `length` 0 means nothing. */
typedef struct {
    uint8_t bytes[70];
    uint8_t length;
} relay_tx;

void relay_init(relay_state *s, uint32_t now);
/* Validate a received frame and queue it for forwarding. */
enum relay_verdict relay_receive(relay_state *s, const uint8_t *data, uint8_t length, uint32_t now);
/* Pick the next frame if the off-time has elapsed. Events first, then the
 * oldest waiting telemetry; telemetry waiting > 2 s is discarded. */
bool relay_next(relay_state *s, uint32_t now, relay_tx *out);
/* Report the end of a transmission started from relay_next (airtime measured). */
void relay_sent(relay_state *s, uint32_t now, uint32_t airtime_ms, uint8_t length);
/* Off-time after a transmission: >= 99 x airtime, never below the protocol minimum. */
uint32_t relay_off_time(uint32_t airtime_ms, uint8_t length);
#endif
