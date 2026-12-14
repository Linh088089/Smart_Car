/**
 * Flight recorder core: platform-independent, no dynamic allocation, wrap-safe.
 * Single writer: all recording happens on the Arduino loopTask.
 * Freeze-in-place: the FIRST trigger stops the main ring and diverts new events
 * to a small tail ring, so pre-fault history survives ordinary ARM/DISARM cycles.
 * An explicit diagnostic reset (serial 'F') re-arms recording.
 * DIAGNOSTIC ONLY: nothing here influences control decisions.
 */
#pragma once
#include <stdint.h>
#include <string.h>

#define FR_CAP        256U  /* main ring: 16 B each, ~4 s at ~60 ev/s */
#define FR_POST        24U  /* events still recorded after the first trigger, then the ring stops */
#define FR_GAP_EVT_MS  50U
#define FR_GAP_BAD_MS 150U  /* loop gap counted separately while ARMed */

enum FrEventId : uint8_t {
    FR_DEQ = 1,   /* a=cmd type b=queue latency ms c=seq d=WS receive ms */
    FR_TXD,       /* a=esp_err b=dir<<8|duty c=ms since WS receive d=txq<<24|tx_fail_count */
    FR_REJ,       /* a=cmd type c=reason string ptr (resolved offline) d=seq */
    FR_ALERT,     /* c=TWAI alert bits d=tx_failed_count b=msgs_to_tx */
    FR_TMO,       /* a=1 voice c=elapsed ms */
    FR_GAP,       /* a=slow fn b=gap ms c=busy us d=slowest fn us */
    FR_STMV,      /* a=old veh b=new|flags<<8 c=telemetry age ms */
    FR_OWN,       /* a=revoke reason c=controller id */
    FR_CANCEL,    /* a=armed before c=reason ptr */
    FR_DISARMTX   /* a=esp_err d=txq<<24|tx_fail_count */
};

enum FrFunc : uint8_t { FRF_CAN, FRF_WIFI, FRF_WS, FRF_PARSER, FRF_TEL, FRF_TEXTALL, FRF_COUNT };

struct FrEvent { uint32_t t; uint8_t id, a; uint16_t b; uint32_t c, d; };

struct FrCore {
    FrEvent ring[FR_CAP];
    uint16_t head, filled, post;
    bool     frozen;
    uint8_t  trigger_kind;        /* 0 none, else 1-based kind */
    uint32_t trigger_ms;
    /* kind 4 latch: an armed loop gap >= FR_GAP_BAD_MS was seen; the glue layer
     * turns it into a freeze (kind=4) at the next Poll. Never influences control. */
    uint32_t gap_arm_bad_ms, gap_arm_bad_at_ms;
    /* loop timing (wrap-safe unsigned arithmetic) */
    bool     started;
    uint32_t prev_start_us, prev_busy_us;
    uint8_t  iter_slow_fn;  uint32_t iter_slow_us;
    uint32_t gap_evt_count, gap_bad_count_armed, armed_gap_max_ms, armed_gap_at_ms;
    /* 1 s window */
    uint32_t win_start_ms, win_gap_us, win_gap_at_ms, win_busy_max_us, win_fn_us[FRF_COUNT], win_slow_us;
    uint8_t  win_slow_fn, last_slow_fn;
    uint32_t last_win_gap_ms, last_win_gap_at_ms, last_win_busy_us, last_win_slow_us;
    /* end-to-end DRIVE timing (latest values; read by the snapshot) */
    uint32_t ws_rx_ms, last_drv_tx_ms, last_stop_tx_ms, last_accept_ms;
};

static inline void fr_reset_all(FrCore* c) { memset(c, 0, sizeof(*c)); }

static inline void fr_rec(FrCore* c, uint32_t now_ms, uint8_t id, uint8_t a, uint16_t b, uint32_t cc, uint32_t d)
{
    if (c->frozen && c->post == 0U) return;          /* history preserved; only an explicit reset re-arms */
    if (c->frozen) --c->post;
    FrEvent* e = &c->ring[c->head];
    e->t = now_ms; e->id = id; e->a = a; e->b = b; e->c = cc; e->d = d;
    if (++c->head >= FR_CAP) c->head = 0;
    if (c->filled < FR_CAP) ++c->filled;
}

static inline void fr_func(FrCore* c, uint8_t fn, uint32_t us)
{
    if (fn >= FRF_COUNT) return;
    if (us > c->win_fn_us[fn]) c->win_fn_us[fn] = us;
    if (us > c->iter_slow_us) { c->iter_slow_us = us; c->iter_slow_fn = fn; }
}

/* Wrap-safe loop timing. gap = time between consecutive loop() entries. */
static inline void fr_loop_begin(FrCore* c, uint32_t now_us, uint32_t now_ms, bool armed)
{
    if (c->started) {
        const uint32_t gap_us = now_us - c->prev_start_us;
        if (gap_us > c->win_gap_us) { c->win_gap_us = gap_us; c->win_gap_at_ms = now_ms; }
        if (c->prev_busy_us > c->win_busy_max_us) c->win_busy_max_us = c->prev_busy_us;
        const uint32_t gap_ms = gap_us / 1000U;
        if (gap_ms >= FR_GAP_EVT_MS) {
            ++c->gap_evt_count;
            if (armed) {
                ++c->gap_bad_count_armed;
                if (gap_ms > c->armed_gap_max_ms) { c->armed_gap_max_ms = gap_ms; c->armed_gap_at_ms = now_ms; }
                /* kind-4 latch: first gap >= FR_GAP_BAD_MS (150 ms) while armed.
                 * Recorded here, frozen by the glue layer (FlightRecorder_Poll) which
                 * has access to the kind constant. DIAGNOSTIC ONLY: no control effect. */
                if (gap_ms >= FR_GAP_BAD_MS && c->gap_arm_bad_ms == 0U) {
                    c->gap_arm_bad_ms = gap_ms;
                    c->gap_arm_bad_at_ms = now_ms;
                }
            }
            fr_rec(c, now_ms, FR_GAP, c->last_slow_fn, gap_ms > 65535U ? 65535U : (uint16_t)gap_ms, c->last_win_busy_us, c->last_win_slow_us);
        }
    }
    c->started = true;
    c->prev_start_us = now_us;
    c->iter_slow_us = 0; c->iter_slow_fn = 0;
}

static inline void fr_loop_end(FrCore* c, uint32_t now_us)
{
    c->prev_busy_us = now_us - c->prev_start_us;
    c->last_win_busy_us = c->prev_busy_us;   /* reported with the next GAP event */
    c->last_win_slow_us = c->iter_slow_us; c->last_slow_fn = c->iter_slow_fn;
}

/* Returns true once per second; caller reads the window values then clears them. */
static inline bool fr_window_roll(FrCore* c, uint32_t now_ms)
{
    if ((uint32_t)(now_ms - c->win_start_ms) < 1000U) return false;
    c->win_start_ms = now_ms;
    c->last_win_gap_ms = c->win_gap_us / 1000U;
    c->last_win_gap_at_ms = c->win_gap_at_ms;
    return true;
}

static inline void fr_window_clear(FrCore* c)
{
    c->win_gap_us = 0; c->win_busy_max_us = 0;
    memset(c->win_fn_us, 0, sizeof(c->win_fn_us));
}

/* First trigger: keep recording FR_POST more events, then stop. Returns false if already triggered. */
static inline bool fr_freeze(FrCore* c, uint32_t now_ms, uint8_t kind)
{
    if (c->frozen) return false;
    c->frozen = true; c->post = FR_POST; c->trigger_kind = kind; c->trigger_ms = now_ms;
    return true;
}

/* Explicit diagnostic reset (serial 'F'). */
static inline void fr_unfreeze(FrCore* c)
{
    c->frozen = false; c->trigger_kind = 0; c->post = 0; c->head = c->filled = 0;
}

/* Oldest-first index of the i-th record. The device dump emits raw ring slots; head/filled are in meta[30..31]. */
static inline uint16_t fr_ring_index(uint16_t head, uint16_t filled, uint16_t i)
{
    const uint16_t start = (filled < FR_CAP) ? 0 : head;
    uint16_t k = (uint16_t)(start + i);
    return k >= FR_CAP ? (uint16_t)(k - FR_CAP) : k;
}
