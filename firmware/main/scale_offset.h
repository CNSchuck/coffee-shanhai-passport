// Scale-side auto-zero compensation (v5.39).
// The DOT can zero itself without a tare from us (observed after
// brew target and after CERA direct/heating extraction stops).
// When the raw reading collapses from a real load to ~0 in a
// no-auto-zero context, keep the lost weight as a display offset
// so the finished reading stays on screen until manual end.
// Pure logic, host-testable. Weights in tenths of a gram.
#pragma once

#include <stdbool.h>
#include <stdint.h>

static inline bool scale_offset_compensate(int32_t prev_raw_tenths,
                                           int32_t raw_tenths,
                                           int32_t offset_tenths,
                                           bool no_auto_zero_ctx,
                                           uint32_t ms_since_tare,
                                           int32_t *new_offset_tenths)
{
    int32_t prev_disp = prev_raw_tenths + offset_tenths;
    if (!no_auto_zero_ctx || ms_since_tare <= 2000 ||
        prev_disp < 100 || raw_tenths <= -20 || raw_tenths >= 20 ||
        prev_disp - (raw_tenths + offset_tenths) < 80)
        return false;
    if (new_offset_tenths)
        *new_offset_tenths = prev_disp - raw_tenths;
    return true;
}
