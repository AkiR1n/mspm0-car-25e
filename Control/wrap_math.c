#include "wrap_math.h"

#include <limits.h>

int32_t WrapMath_CounterDeltaU32(uint32_t current, uint32_t previous)
{
    const uint32_t delta = current - previous;

    if (delta <= (uint32_t)INT32_MAX) {
        return (int32_t)delta;
    }
    if (delta == 0x80000000u) {
        return INT32_MIN;
    }
    return -(int32_t)((~delta) + 1u);
}

uint32_t WrapMath_ElapsedU32(uint32_t now, uint32_t previous)
{
    return now - previous;
}
