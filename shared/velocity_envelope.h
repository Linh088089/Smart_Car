#ifndef SMART_CART_VELOCITY_ENVELOPE_H
#define SMART_CART_VELOCITY_ENVELOPE_H

#include <stdint.h>

/* Existing 0x100 DLC8 mode 1 is legacy; negotiated mode 3 is v2.
 * Numeric representation is not a physical operating authorization. */
#define VELOCITY_WIRE_MIN_CMPS 5U
#define VELOCITY_WIRE_MAX_CMPS 400U
#define VELOCITY_LEGACY_MAX_CMPS 100U
#define VELOCITY_MODE_WIDE 3U
#define VELOCITY_WIDE_BEGIN_BIT 0x80U
#define VELOCITY_CAP_WIDE 0x80U
#define VELOCITY_CAP_ENGINEERING 0x20U
#define VELOCITY_CAP_NOMINAL_BOUNDED 0x40U
#define VELOCITY_CAP_RETIRED_BENCH_BEGIN VELOCITY_CAP_NOMINAL_BOUNDED
#define VELOCITY_READY_MASK 0x06U
#define VELOCITY_ENGINEERING_MS 8000U
#define VELOCITY_ENGINEERING_MIN_CMPS 30U
#define VELOCITY_ENGINEERING_MAX_CMPS 70U
#define VELOCITY_DUTY_CEILING_PCT 95U

/* Group D V6.2 nominal voice PI velocity setpoint range (both directions 0.07-0.90 m/s, step 0.01 m/s).
 * Note: This is the nominal PI command range, NOT a Manual PWM limiter (Manual PWM remains 10-100% unrestricted)
 * and NOT a claim that every endpoint is physically achievable under load (e.g. reverse 10-20% PWM is NO_ROTATION
 * and 0.90 m/s saturates near the 95% PI ceiling). */
#define VELOCITY_FORWARD_MIN_CMPS 7U
#define VELOCITY_FORWARD_MAX_CMPS 90U
#define VELOCITY_REVERSE_MIN_CMPS 7U
#define VELOCITY_REVERSE_MAX_CMPS 90U

#define VELOCITY_VALID_ENVELOPE(lo, hi) \
    ((lo) >= VELOCITY_WIRE_MIN_CMPS && (hi) >= (lo) && (hi) <= VELOCITY_WIRE_MAX_CMPS)

#if (VELOCITY_FORWARD_MIN_CMPS || VELOCITY_FORWARD_MAX_CMPS) && !VELOCITY_VALID_ENVELOPE(VELOCITY_FORWARD_MIN_CMPS, VELOCITY_FORWARD_MAX_CMPS)
#error Invalid physical forward velocity envelope
#endif
#if (VELOCITY_REVERSE_MIN_CMPS || VELOCITY_REVERSE_MAX_CMPS) && !VELOCITY_VALID_ENVELOPE(VELOCITY_REVERSE_MIN_CMPS, VELOCITY_REVERSE_MAX_CMPS)
#error Invalid physical reverse velocity envelope
#endif
#if defined(SPEED_CTRL_CALIBRATION_CONFIRMED) && SPEED_CTRL_CALIBRATION_CONFIRMED && !(VELOCITY_FORWARD_MAX_CMPS || VELOCITY_REVERSE_MAX_CMPS)
#error Cannot enable production velocity without a validated physical envelope
#endif

/* Keep the original low byte for numeric values on the wire. Byte 5 uses
 * bit7 for session begin and bits 0..6 for the high part (mode 3 only). */
static inline uint16_t VelocityWide_Decode(uint8_t flags_high, uint8_t low)
{
    return ((uint16_t)(flags_high & 0x7fU) << 8U) | low;
}
static inline uint8_t VelocityWide_Meta(uint16_t cmps, int begin)
{
    return (uint8_t)((cmps >> 8U) | (begin ? VELOCITY_WIDE_BEGIN_BIT : 0U));
}
static inline int VelocityEngineering_Status(uint8_t caps)
{
    return (caps & (VELOCITY_CAP_WIDE | VELOCITY_CAP_ENGINEERING | VELOCITY_CAP_NOMINAL_BOUNDED | 0x04U)) ==
        (VELOCITY_CAP_WIDE | VELOCITY_CAP_ENGINEERING);
}
static inline int VelocityNominal_Status(uint8_t caps)
{
    return (caps & (VELOCITY_CAP_WIDE | VELOCITY_CAP_NOMINAL_BOUNDED | VELOCITY_CAP_ENGINEERING | 0x04U | 0x01U)) ==
        (VELOCITY_CAP_WIDE | VELOCITY_CAP_NOMINAL_BOUNDED);
}
static inline uint32_t VelocityEngineering_Limits(uint8_t direction)
{
    return direction == 2U ? ((uint32_t)VELOCITY_ENGINEERING_MIN_CMPS << 16U) | VELOCITY_ENGINEERING_MAX_CMPS : 0U;
}
/* Optional Dashboard JSON packs min/max as two 16-bit fields into a u32. */
static inline uint32_t VelocityEnvelope_Limits(uint8_t direction)
{
    if (direction == 2U) return ((uint32_t)VELOCITY_FORWARD_MIN_CMPS << 16U) | VELOCITY_FORWARD_MAX_CMPS;
    if (direction == 1U) return ((uint32_t)VELOCITY_REVERSE_MIN_CMPS << 16U) | VELOCITY_REVERSE_MAX_CMPS;
    return 0U;
}

/* Legacy telemetry consumers can only express limits up to legacy CAN capacity. */
static inline uint32_t VelocityEnvelope_Advertised(uint32_t limits, uint8_t caps)
{
    if (caps & VELOCITY_CAP_WIDE) return limits;
    const uint32_t lo = limits >> 16U;
    uint32_t hi = limits & 0xffffU;
    if (!limits || lo > VELOCITY_LEGACY_MAX_CMPS) return 0U;
    if (hi > VELOCITY_LEGACY_MAX_CMPS) hi = VELOCITY_LEGACY_MAX_CMPS;
    return (lo << 8U) | hi;
}

static inline int VelocityEnvelope_Contains(uint32_t limits, uint16_t cmps)
{
    return limits != 0U && cmps >= (limits >> 16U) && cmps <= (limits & 0xffffU);
}

#endif
