#include "encoder_diag_format.h"

static int64_t subtract_saturating(int64_t value, int64_t origin)
{
    if (origin > 0 && value < INT64_MIN + origin) return INT64_MIN;
    if (origin < 0 && value > INT64_MAX + origin) return INT64_MAX;
    return value - origin;
}

size_t EncoderDiag_FormatInt64(char *out, size_t capacity, int64_t value)
{
    char reversed[20];
    size_t digits = 0U;
    size_t length;
    uint64_t magnitude;
    const uint8_t negative = value < 0;

    if (negative) {
        /* Avoid negating INT64_MIN directly. */
        magnitude = (uint64_t)(-(value + 1)) + 1U;
    } else {
        magnitude = (uint64_t)value;
    }

    do {
        reversed[digits++] = (char)('0' + (magnitude % 10U));
        magnitude /= 10U;
    } while (magnitude != 0U && digits < sizeof(reversed));

    length = digits + (negative ? 1U : 0U);
    if (capacity == 0U || out == NULL) return length;

    if (capacity <= length) {
        out[0] = '\0';
        return length;
    }

    size_t index = 0U;
    if (negative) out[index++] = '-';
    while (digits > 0U) out[index++] = reversed[--digits];
    out[index] = '\0';
    return length;
}

void EncoderDiag_SetOrigin(EncoderDiagOrigin_t *origin, int64_t ticks, int64_t distance_mm)
{
    if (origin == NULL) return;
    origin->tick_origin = ticks;
    origin->distance_origin_mm = distance_mm;
    origin->reset_pending = 1U;
}

int64_t EncoderDiag_RelativeTicks(const EncoderDiagOrigin_t *origin, int64_t ticks)
{
    return origin == NULL ? ticks : subtract_saturating(ticks, origin->tick_origin);
}

int64_t EncoderDiag_RelativeDistanceMm(const EncoderDiagOrigin_t *origin, int64_t distance_mm)
{
    return origin == NULL ? distance_mm : subtract_saturating(distance_mm, origin->distance_origin_mm);
}

void EncoderDiag_ClearResetPending(EncoderDiagOrigin_t *origin)
{
    if (origin != NULL) origin->reset_pending = 0U;
}
