#ifndef ENCODER_DIAG_FORMAT_H
#define ENCODER_DIAG_FORMAT_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    int64_t tick_origin;
    int64_t distance_origin_mm;
    uint8_t reset_pending;
} EncoderDiagOrigin_t;

/* Returns the required character count excluding NUL, like snprintf. */
size_t EncoderDiag_FormatInt64(char *out, size_t capacity, int64_t value);
void EncoderDiag_SetOrigin(EncoderDiagOrigin_t *origin, int64_t ticks, int64_t distance_mm);
int64_t EncoderDiag_RelativeTicks(const EncoderDiagOrigin_t *origin, int64_t ticks);
int64_t EncoderDiag_RelativeDistanceMm(const EncoderDiagOrigin_t *origin, int64_t distance_mm);
void EncoderDiag_ClearResetPending(EncoderDiagOrigin_t *origin);

#endif
