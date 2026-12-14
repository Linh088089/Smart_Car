#ifndef RESET_CAUSE_H
#define RESET_CAUSE_H

#include <stdint.h>

/**
 * Capture hardware reset status register early at boot and immediately clear
 * the hardware reset flags (RMVF) so subsequent resets never report accumulated
 * stale flags from earlier boot cycles.
 */
static inline uint32_t ResetCause_CaptureAndClear(volatile uint32_t *csr_reg, uint32_t rmvf_mask)
{
    if (!csr_reg) return 0U;
    uint32_t snapshot = *csr_reg;
    *csr_reg = snapshot | rmvf_mask;
    return snapshot;
}

#endif /* RESET_CAUSE_H */
