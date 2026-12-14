#ifndef PI_BENCH_POLICY_H
#define PI_BENCH_POLICY_H
#include <stdbool.h>
#include <stdint.h>

/* A local grant is not a motion command. It permits one fresh physical-forward
 * manual hold (CAN REVERSE, open-loop 10% carrier), never an auto restart. */
#define PI_BENCH_GRANT_MS 12000U
#define PI_BENCH_RUN_MS 8000U
#define PI_BENCH_CARRIER_DUTY 10U

typedef enum { PI_BENCH_IDLE, PI_BENCH_WAIT, PI_BENCH_START, PI_BENCH_RUN, PI_BENCH_ABORT } PiBenchAction;

typedef enum { PI_END_NONE, PI_END_INTERLOCK, PI_END_LEASE_LOST, PI_END_STOP,
    PI_END_TIMEOUT, PI_END_UNEXPECTED_BEGIN } PiBenchEnd;

/* Safety event takes precedence over an otherwise ordinary stop/expiry. */
static inline PiBenchEnd PiBenchAppEnd(bool healthy, bool fresh, bool accepted_stop, bool carrier,
                                      uint32_t elapsed_ms, bool unexpected_begin)
{
    if (!healthy) return PI_END_INTERLOCK;
    if (!fresh) return PI_END_LEASE_LOST;
    if (accepted_stop) return PI_END_STOP;
    if (unexpected_begin) return PI_END_UNEXPECTED_BEGIN;
    if (carrier && elapsed_ms >= PI_BENCH_RUN_MS) return PI_END_TIMEOUT;
    return PI_END_NONE;
}

static inline bool PiBenchTargetValid(uint8_t cmps) { return cmps == 30U || cmps == 50U || cmps == 75U; }

static inline PiBenchAction PiBenchDecide(uint32_t now, uint32_t grant, uint32_t start, bool running,
                                         bool healthy, bool fresh, bool stop, bool carrier, uint32_t rx)
{
    if (!healthy || (now - (running ? start : grant) >= (running ? PI_BENCH_RUN_MS : PI_BENCH_GRANT_MS))) return PI_BENCH_ABORT;
    if (running) return fresh && carrier ? PI_BENCH_RUN : PI_BENCH_ABORT;
    if (!fresh || stop) return PI_BENCH_WAIT;
    const uint32_t after_grant = rx - grant;
    return carrier && after_grant > 0U && after_grant < 0x80000000UL ? PI_BENCH_START : PI_BENCH_ABORT;
}
#endif
