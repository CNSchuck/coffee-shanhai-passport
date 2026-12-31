#include <assert.h>
#include <stdio.h>
#include "scale_offset.h"

int main(void)
{
    int32_t off = 0;
    // CERA direct/heating done: 36.0 g collapses to scale-side 0.
    assert(scale_offset_compensate(360, 0, 0, true, 5000, &off));
    assert(off == 360);
    assert(0 + off == 360); // done page keeps 36.0 g
    // Drips after compensation still add live.
    assert(12 + off == 372);
    // No context (setup / pour-over dose weighing): no compensation.
    off = 0;
    assert(!scale_offset_compensate(360, 0, 0, false, 5000, &off));
    assert(off == 0);
    // Our own recent tare: collapse is expected, do not compensate.
    assert(!scale_offset_compensate(360, 0, 0, true, 1000, &off));
    // Cup removal to clear negative is not scale-side zero.
    assert(!scale_offset_compensate(360, -380, 0, true, 5000, &off));
    // Small load / small drop: ignore.
    assert(!scale_offset_compensate(50, 0, 0, true, 5000, &off));
    assert(!scale_offset_compensate(360, 300, 0, true, 5000, &off));
    printf("test_scale_offset: PASS\n");
    return 0;
}
